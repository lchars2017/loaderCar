/**
 * @file src/app/robot_system.cpp
 * @brief 整车装配实现：构造各模块、应用配置并登记周期任务。
 */
#include "app/robot_system.h"

#include "config/calib.h"
#include "config/config.h"
#include "hal/hal.h"
#include "osa/osa.h"

namespace {

/** @brief 没有调试串口时使用的空实现。 */
class NullSerialPort : public hal::SerialPort {
 public:
  /** @brief 空操作。 @param[in] 波特率，忽略。 */
  void begin(uint32_t) override {}
  /** @brief 永远没有数据。 @return -1。 */
  int read() override { return -1; }
  /** @brief 丢弃所有数据。 @param[in] 数据缓冲区，忽略。 @param[in] len 字节数。 @return len。 */
  uint8_t write(const uint8_t*, uint8_t len) override { return len; }
  /** @brief 报告固定的剩余空间。 @return 64。 */
  uint8_t writeFree() override { return 64; }
};

NullSerialPort g_null_serial;

/** @brief 没有装姿态传感器时使用的空实现：每次读取都失败。 */
class NullImu : public hal::Imu {
 public:
  /** @brief 不做任何事。 */
  void begin() override {}
  /**
   * @brief 总是读取失败。
   * @param[out] s 不使用。
   * @return 总是返回 false。
   */
  bool read(hal::ImuSample& s) override {
    (void)s;
    return false;
  }
};

NullImu g_null_imu;

const uint16_t kWatchdogMs = 2000;  // 程序卡死 2 s 后看门狗复位

}  // namespace

RobotSystem* RobotSystem::instance_ = 0;

RobotSystem::RobotSystem(const HalDevices& devices)
    : serial_(devices.serial != 0 ? devices.serial : &g_null_serial),
      base_(devices.left_motor, devices.right_motor, &time_odom_),
      mobility_(base_),
      probe_l_(devices.range),
      probe_r_(devices.range2),
      stereo_(probe_l_, probe_r_),
      attitude_(devices.imu != 0 ? *devices.imu : g_null_imu),
      fusion_(attitude_),
      bucket_(devices.servo),
      api_(mobility_, base_, stereo_, landmark_, pose_, align_, attitude_, bucket_),
      console_(*serial_, api_,
               ConsoleDevices(devices.left_encoder, devices.right_encoder, devices.servo)) {
  instance_ = this;
  // 有编码器时用编码器推算位姿，否则按指令速度积分
  bool has_encoder = devices.left_encoder != 0 && devices.right_encoder != 0;
  enc_odom_.setup(devices.left_encoder, devices.right_encoder, ENC_LF_INVERT != 0, ENC_RF_INVERT != 0);
  IOdometry* wheels = has_encoder ? static_cast<IOdometry*>(&enc_odom_) : static_cast<IOdometry*>(&time_odom_);
  fusion_.setWheels(wheels);
  // 装有姿态传感器时，航向角用陀螺仪与编码器融合的结果；否则直接使用车轮里程计
  has_imu_ = devices.imu != 0;
  base_.setOdometry(has_imu_ ? static_cast<IOdometry*>(&fusion_) : wheels);
  api_.setImuPresent(has_imu_);
}

void RobotSystem::applyConfig() {
  WheelCalib left = {static_cast<int16_t>(cfg::get(cfg::Id::motor_l_deadband)),
                     static_cast<int16_t>(cfg::get(cfg::Id::motor_l_gain))};
  WheelCalib right = {static_cast<int16_t>(cfg::get(cfg::Id::motor_r_deadband)),
                      static_cast<int16_t>(cfg::get(cfg::Id::motor_r_gain))};
  int16_t wheel_base = static_cast<int16_t>(cfg::get(cfg::Id::wheel_base_mm));
  base_.setCalib(left, right);
  base_.setWheelBaseMm(wheel_base);
  base_.setMaxSpeed(static_cast<int16_t>(cfg::get(cfg::Id::max_speed_mm_s)));
  base_.setAccel(static_cast<int16_t>(cfg::get(cfg::Id::accel_mm_s2)),
                 static_cast<int16_t>(cfg::get(cfg::Id::decel_mm_s2)));
  base_.setTurnAccel(static_cast<int16_t>(cfg::get(cfg::Id::turn_accel_deg_s2)),
                     static_cast<int16_t>(cfg::get(cfg::Id::turn_decel_deg_s2)));
  time_odom_.setWheelBaseMm(wheel_base);
  enc_odom_.setWheelBaseMm(wheel_base);
  // 每个计数对应的距离：π × 轮子直径 / 每圈计数
  int32_t cpr = cfg::get(cfg::Id::enc_cpr);
  if (cpr < 1) cpr = 1;
  enc_odom_.setMmPerCount(3.14159265f * static_cast<float>(cfg::get(cfg::Id::wheel_dia_mm)) / static_cast<float>(cpr));
}

void RobotSystem::init(uint32_t now_ms, bool run_mode) {
  run_mode_ = run_mode;
  // 配置：EEPROM 中的数据无效时使用默认值
  if (!cfg::load()) cfg::defaults();
  // 标定块独立于配置表：没有有效槽时保持默认值，未标定类别由 cal::valid() 判断
  cal::load();

  // 上电安全：电机输出为 0，舵机立即输出初始位
  base_.begin();
  bucket_.begin();
  stereo_.begin();
  attitude_.begin();
  const Pose origin = {0.0f, 0.0f, 0.0f};
  time_odom_.reset(origin);
  enc_odom_.reset(origin);
  pose_.reset(origin);
  fusion_.reset(origin);
  applyConfig();

  hal::pinConfig(PIN_LED, hal::PinOutput);
  hal::pinWrite(PIN_LED, false);
#if PIN_START_SIGNAL >= 0
  hal::pinConfig(PIN_START_SIGNAL, hal::PinInputPullup);
#endif

  api_.begin(now_ms);
  // 运行模式：只在上电复位时自动开始任务；看门狗、欠压或手动复位后回到待命，
  // 防止任务进行到一半复位后小车自己冲出去重新跑。
  const bool auto_start = run_mode_ && hal::resetReason() == hal::ResetPowerOn;
  api_.setRunMode(run_mode_, auto_start);
  serial_->begin(DEBUG_BAUD);
  console_.begin(now_ms, run_mode_);

  // 姿态传感器在位时校准陀螺仪零偏。上电时小车必须是静止的。
  // 校准要连续读取几十个样本，大约占用 100 ms，只在初始化时做一次。
  imu_calibrated_ = has_imu_ ? attitude_.calibrate() : false;

  // 周期任务：周期和预算是初始值，实测后调整（用串口命令 tasks 查看）。
  // 底盘控制任务的预算比较大，因为航向融合要在其中读取一次 MPU6050（I2C，约 0.5 ms）。
  osa::taskAdd(&RobotSystem::taskSafety, 10, 100);   // 安全监控
  osa::taskAdd(&RobotSystem::taskMotion, 20, 1500);  // 底盘控制（含读取姿态传感器）
  osa::taskAdd(&RobotSystem::taskBucket, 20, 300);   // 工作臂控制
  osa::taskAdd(&RobotSystem::taskRange, 60, 200);    // 测距：每次推进一路，两路交替，每路 120 ms 一次
  osa::taskAdd(&RobotSystem::taskMission, 20, 500);  // 感知与任务流程
  osa::taskAdd(&RobotSystem::taskConsole, 10, 500);  // 调试通信

#if WATCHDOG_ENABLE
  hal::watchdogEnable(kWatchdogMs);
#endif
}

void RobotSystem::updateLed(uint32_t now_ms) {
  // 运行中常亮，待命慢闪，故障快闪
  RobotState state = api_.status().state;
  // GoToB 到 Dump 之间的状态都是任务执行中
  bool running = state >= RobotState::GoToB && state <= RobotState::Dump;
  // 任务结束时指示灯常亮，表示程序已经结束（规则 R25 要求用视觉信号指示结束）
  uint32_t period = state == RobotState::Fault ? 100 : running ? 250 : 500;
  bool level = state == RobotState::Finished ? true : ((now_ms / period) & 1) != 0;
  hal::pinWrite(PIN_LED, level);
}

// ---------------------------------------------------------------------------
// 周期任务。它们都不能阻塞。
// ---------------------------------------------------------------------------
void RobotSystem::taskSafety(uint32_t now_ms) {
  RobotSystem& r = *instance_;
  r.api_.updateSafety(now_ms);
#if PIN_START_SIGNAL >= 0
  r.api_.setStartSignal(hal::pinRead(PIN_START_SIGNAL));
#endif
  r.updateLed(now_ms);
}

void RobotSystem::taskMotion(uint32_t now_ms) {
  (void)now_ms;
  RobotSystem& r = *instance_;
  r.applyConfig();  // 配置可能刚被串口命令修改
  r.api_.updateMotion(hal::micros());
}

void RobotSystem::taskBucket(uint32_t now_ms) {
  instance_->api_.updateBucket(now_ms);
}

void RobotSystem::taskRange(uint32_t now_ms) {
  instance_->stereo_.update(now_ms);
}

void RobotSystem::taskMission(uint32_t now_ms) {
  instance_->api_.update(now_ms);
}

void RobotSystem::taskConsole(uint32_t now_ms) {
  instance_->console_.update(now_ms);
}
