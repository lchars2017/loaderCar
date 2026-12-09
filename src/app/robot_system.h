/**
 * @file src/app/robot_system.h
 * @brief 整车的对象装配和任务登记。
 * @details
 * RobotSystem 把中间层的各个模块和调度接口连接起来，并把周期任务登记到
 * OS 适配层。它只使用 HAL 的抽象接口，所以同一份代码既在小车上运行，
 * 也在 PC 上用模拟 HAL 做集成测试。具体的设备驱动由 main.cpp 创建并传入。
 *
 * 这个类的对象必须静态分配（全局变量），它的体积较大，不能放在栈上。
 */
#pragma once

#include <stdint.h>

#include "app/console/serial_console.h"
#include "app/robot_api.h"
#include "control/bucket/bucket_controller.h"
#include "control/detection/range_probe.h"
#include "control/detection/stereo_range.h"
#include "app/heading_fusion.h"
#include "control/mobility/drive_base.h"
#include "control/mobility/mobility.h"
#include "control/mobility/odometry.h"
#include "control/perception/perception.h"

/** @brief 整车用到的 HAL 设备。 */
struct HalDevices {
  hal::DcMotor& left_motor;
  hal::DcMotor& right_motor;
  hal::PwmServo* const* servo;   ///< 指向按关节编号排列的 4 个指针，没有使用的关节为空指针
  hal::RangeSensor& range;       ///< 超声波 #1（左前）
  hal::RangeSensor& range2;      ///< 超声波 #2（右前）
  hal::Imu* imu;                 ///< 姿态传感器（MPU6050），可以为空指针
  hal::Encoder* left_encoder;    ///< 可以为空指针：没有编码器时使用时间里程计
  hal::Encoder* right_encoder;
  hal::SerialPort* serial;       ///< 调试串口，可以为空指针
};

/** @brief 整车对象：装配各模块、初始化硬件并登记周期任务。 */
class RobotSystem {
 public:
  /**
   * @brief 构造整车对象。
   * @param[in] devices 具体硬件设备的引用。
   */
  explicit RobotSystem(const HalDevices& devices);

  /**
   * @brief 上电后调用一次。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @param[in] run_mode true 表示运行模式（比赛自动流程），false 为调试模式。
   * @note 加载配置、初始化各模块、登记周期任务、启用看门狗；运行模式下
   *       只在「上电复位」时自动开始任务，其余复位（看门狗、欠压、手动）回到待命。
   */
  void init(uint32_t now_ms, bool run_mode = false);

  /**
   * @brief 读取调度接口。
   * @return 调度接口的引用。
   */
  RobotApi& api() { return api_; }
  /** @brief 两路超声波的配对。 */
  StereoRange& stereo() { return stereo_; }
  /**
   * @brief 读取车轮里程计自己的位姿，航向角没有经过陀螺仪融合。
   * @return 车轮里程计的位姿。
   */
  Pose wheelPose() const { return fusion_.wheelPose(); }

  /** @brief 姿态估计器。 */
  AttitudeEstimator& attitude() { return attitude_; }
  /** @brief 上电时陀螺仪零偏是否校准成功（没有装姿态传感器时为 false）。 */
  bool imuCalibrated() const { return imu_calibrated_; }

  /**
   * @brief 打开或关闭串口 Shell 的交互式编辑。
   * @param[in] on true 表示提示符、回显和命令历史。
   * @note 自动化测试在 init() 之前关闭它，保持脚本式输出不变。
   */
  void setConsoleInteractive(bool on) { console_.setInteractive(on); }

 private:
  /**
   * @brief 把配置表中的参数应用到各模块。
   */
  void applyConfig();

  /**
   * @brief 更新状态灯。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void updateLed(uint32_t now_ms);

  // 周期任务的入口
  /** @brief 安全监控任务。 @param[in] now_ms 当前时刻，单位 ms。 */
  static void taskSafety(uint32_t now_ms);
  /** @brief 底盘控制任务。 @param[in] now_ms 当前时刻，单位 ms。 */
  static void taskMotion(uint32_t now_ms);
  /** @brief 工作臂控制任务。 @param[in] now_ms 当前时刻，单位 ms。 */
  static void taskBucket(uint32_t now_ms);
  /** @brief 测距任务。 @param[in] now_ms 当前时刻，单位 ms。 */
  static void taskRange(uint32_t now_ms);
  /** @brief 感知与任务流程任务。 @param[in] now_ms 当前时刻，单位 ms。 */
  static void taskMission(uint32_t now_ms);
  /** @brief 调试通信任务。 @param[in] now_ms 当前时刻，单位 ms。 */
  static void taskConsole(uint32_t now_ms);

  static RobotSystem* instance_;
  bool has_imu_ = false;         ///< 整车上装有姿态传感器
  bool imu_calibrated_ = false;  ///< 上电时陀螺仪零偏校准成功
  bool run_mode_ = false;        ///< 运行模式：比赛自动流程，串口不能控制

  hal::SerialPort* serial_;

  TimeOdometry time_odom_;   ///< 没有编码器时的里程计
  EncoderOdometry enc_odom_; ///< 有编码器时的里程计
  DriveBase base_;
  Mobility mobility_;
  RangeProbe probe_l_;       ///< 左前一路的测距
  RangeProbe probe_r_;       ///< 右前一路的测距
  StereoRange stereo_;       ///< 两路的配对
  LandmarkDetector landmark_;
  PoseEstimator pose_;
  AttitudeEstimator attitude_;  ///< 姿态估计
  StereoAlignController align_;  ///< 距离和相对角对位
  HeadingFusionOdometry fusion_;  ///< 航向融合里程计
  BucketController bucket_;
  RobotApi api_;
  SerialConsole console_;
};