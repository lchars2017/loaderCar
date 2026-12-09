/**
 * @file test/support/robot_rig.h
 * @brief 集成测试用的整车环境。
 * @details
 * 用模拟 HAL 装配 RobotSystem，并模拟一块方形场地：从 (0, 0) 到 (wallX, wallY)，
 * 单位 mm。小车从原点出发，车头朝向 x 轴正方向。超声波朝前，测得的距离是从
 * 车体中心沿车头方向到墙面的距离。超声波测不到低处的货物，所以铲取时只按里程推算。
 *
 * 电机是理想的：实际位置等于里程计推算的位置。
 */
#pragma once

#include <math.h>

#include "app/robot_system.h"
#include "mock/mock_hal.h"
#include "osa/osa.h"

/** @brief 一辆用模拟 HAL 装配的整车，以及它所在的方形场地。 */
struct RobotRig {
  mock::Motor left, right;
  mock::Servo servos[4];
  hal::PwmServo* servoPtr[4];
  mock::RangeSensor range;   ///< 超声波 #1（左前）
  mock::RangeSensor range2;  ///< 超声波 #2（右前）
  mock::Imu imu;             ///< 姿态传感器（MPU6050）
  mock::Encoder enc_left;    ///< 左编码器（默认不接入）
  mock::Encoder enc_right;   ///< 右编码器（默认不接入）
  mock::SerialPort serial;
  RobotSystem* system = 0;
  bool runMode_ = false;         ///< 是否以运行模式启动

  double wallX = 1400;         ///< 场地 x 方向的尺寸，单位 mm
  double wallY = 1400;         ///< 场地 y 方向的尺寸，单位 mm
  double minX = -400;         ///< 场地在 x 方向负侧的边界：小车从场地的角上出发，右侧的传感器才不会伸出场地
  double minY = -400;         ///< 场地在 y 方向负侧的边界
  bool sensorBroken = false;   ///< true：两路超声波都没有回波
  double fixedDistance = -1.0; ///< 大于 0：不管位置如何，两路都返回这个距离
  double fixedAngleDeg10 = 0;  ///< fixedDistance 大于 0 时：两路按这个相对角（0.1°）给出距离差
  bool hasImu = true;          ///< 整车上是否装有姿态传感器
  bool imuBroken = false;      ///< true：姿态传感器读取失败
  double pitchDeg10 = 0;       ///< 车身的俯仰角（0.1°），用来模拟坡道
  double imuYawScale = 1.0;    ///< 陀螺仪的刻度误差：模拟的角速度 = 真实值 × 这个系数
  double lastImuTheta = 0;     ///< 上一次读取陀螺仪时的航向角，rad
  uint32_t lastImuUs = 0;      ///< 上一次读取陀螺仪时的时刻，µs

  static RobotRig* current;

  /**
   * @brief 装配整车并初始化。
   * @param[in] now_ms 上电时刻，单位 ms。
   * @param[in] useEncoders true 表示接入模拟编码器；默认使用时间里程计。
   * @param[in] runMode true 表示运行模式（比赛自动流程）；默认调试模式。
   */
  explicit RobotRig(uint32_t now_ms = 0, bool useEncoders = false, bool runMode = false) {
    runMode_ = runMode;
    for (uint8_t i = 0; i < 4; ++i) servoPtr[i] = &servos[i];
    current = this;
    range.distance = &RobotRig::measureLeft;
    range2.distance = &RobotRig::measureRight;
    imu.fetch = &RobotRig::readImu;
    mock::setTimeUs(0);
    mock::eepromErase();
    mock::gpioReset();
    osa::reset();

    HalDevices devices = {left, right, servoPtr, range, range2, hasImu ? &imu : 0,
                          useEncoders ? &enc_left : 0, useEncoders ? &enc_right : 0, &serial};
    system = new RobotSystem(devices);
    // 自动化测试默认使用脚本式输出，避免提示符/回显改变已有断言
    system->setConsoleInteractive(false);
    system->init(now_ms, runMode_);
  }

  /**
   * @brief 销毁整车对象并清空调度器。
   */
  ~RobotRig() {
    delete system;
    current = 0;
    osa::reset();
  }

  /**
   * @brief 读取调度接口。
   * @return 调度接口的引用。
   */
  RobotApi& api() { return system->api(); }

  /**
   * @brief 打开或关闭串口 Shell 的交互模式。
   * @param[in] on true 表示提示符、回显和历史。
   */
  void setInteractive(bool on) { system->setConsoleInteractive(on); }

  /**
   * @brief 读取整车状态。
   * @return 当前状态快照。
   */
  RobotStatus status() const { return system->api().status(); }

  /**
   * @brief 读取当前任务状态。
   * @return 当前状态。
   */
  RobotState state() const { return system->api().status().state; }

  /**
   * @brief 读取当前故障码。
   * @return 故障码。
   */
  ErrorCode fault() const { return system->api().status().fault; }

  /**
   * @brief 判断是否处于故障状态。
   * @return 有故障时返回 true。
   */
  bool hasFault() const { return system->api().status().fault != ErrorCode::None; }

  /**
   * @brief 模拟超声波测距。
   * @return 从车体中心沿车头方向到场地边界的距离，单位 mm；朝向没有对准墙面时返回 -1。
   */
  /**
   * @brief 模拟左前一路的超声波测距。
   * @return 传感器到墙面的距离，单位 mm；没有回波时返回 -1。
   */
  static double measureLeft() { return measureSide(+1.0); }

  /**
   * @brief 模拟右前一路的超声波测距。
   * @return 传感器到墙面的距离，单位 mm；没有回波时返回 -1。
   */
  static double measureRight() { return measureSide(-1.0); }

  /**
   * @brief 模拟一路超声波：从传感器的安装位置沿车头方向发射一条射线，求它到场地边界的距离。
   * @param[in] side +1 表示左侧的传感器（在车体坐标系的 y 轴正方向），-1 表示右侧。
   * @return 距离，单位 mm；车头没有对准墙面、或者射线打到场地的外面时返回 -1。
   */
  static double measureSide(double side) {
    RobotRig& r = *current;
    if (r.sensorBroken) return -1.0;
    if (r.fixedDistance > 0.0) {
      // 按相对角给出两路距离差：右路比左路远时相对角为正
      double half_diff = 0.5 * static_cast<double>(cfg::get(cfg::Id::range_baseline_mm)) *
                         tan(r.fixedAngleDeg10 / 572.9578);
      return r.fixedDistance + (side > 0 ? -half_diff : half_diff);
    }
    Pose p = r.system->api().status().pose;
    double c = cos(p.theta_rad);
    double s = sin(p.theta_rad);
    // 传感器的位置：车体中心前方 range_sensor_offset_mm，左右偏移基线的一半
    double forward = cfg::get(cfg::Id::range_sensor_offset_mm);
    double lateral = 0.5 * side * cfg::get(cfg::Id::range_baseline_mm);
    double px = p.x_mm + forward * c - lateral * s;
    double py = p.y_mm + forward * s + lateral * c;

    // 求射线与四面墙的交点，取最近的一个
    double best = -1.0;
    /** @brief 场地的一面墙：位置和射线朝向它的分量。 */
    struct Wall {
      double value;
      double direction;
    } walls[4] = {{r.minX, -c}, {r.wallX, c}, {r.minY, -s}, {r.wallY, s}};
    for (const Wall& w : walls) {
      if (w.direction <= 1e-6) continue;
      bool vertical = (&w == &walls[0] || &w == &walls[1]);
      double along = 0.0;  // 射线方向上到这面墙的距离
      if (vertical) {
        along = (w.value - px) / c;
      } else {
        along = (w.value - py) / s;
      }
      if (along <= 0.0) continue;
      // 入射点必须在这面墙的范围之内
      double hit_x = px + along * c;
      double hit_y = py + along * s;
      if (hit_x < r.minX - 1.0 || hit_x > r.wallX + 1.0 || hit_y < r.minY - 1.0 || hit_y > r.wallY + 1.0) continue;
      // 车头与墙面法线的夹角要在波束范围之内（约 15°），否则回波太弱
      double alignment = vertical ? fabs(c) : fabs(s);
      if (alignment < 0.966) continue;
      double distance = along;
      if (best < 0.0 || distance < best) best = distance;
    }
    return best;
  }

  /**
   * @brief 模拟读取一次 MPU6050。
   * @details 角速度取整车航向角的真实变化率（再乘上刻度误差），加速度按俯仰角给出重力分量。
   * @param[out] s 读出的采样。
   * @return 读取成功时返回 true。
   */
  static bool readImu(hal::ImuSample& s) {
    RobotRig& r = *current;
    if (r.imuBroken) return false;
    // 真实的角速度取车轮里程计的航向角变化率（不能取融合后的航向角，那正是用陀螺仪算出来的）
    double theta = r.system->wheelPose().theta_rad;
    uint32_t now = mock::nowUs();
    double rate = 0.0;
    if (now > r.lastImuUs && now - r.lastImuUs < 100000UL) {
      rate = (theta - r.lastImuTheta) / (static_cast<double>(now - r.lastImuUs) * 1e-6);
    }
    r.lastImuTheta = theta;
    r.lastImuUs = now;
    s.t_us = now;
    s.gyro_mrad_s[0] = 0;
    s.gyro_mrad_s[1] = 0;
    s.gyro_mrad_s[2] = static_cast<int16_t>(rate * 1000.0 * r.imuYawScale);
    double pitch = r.pitchDeg10 / 572.9578;
    s.accel_mg[0] = static_cast<int16_t>(-1000.0 * sin(pitch));
    s.accel_mg[1] = 0;
    s.accel_mg[2] = static_cast<int16_t>(1000.0 * cos(pitch));
    return true;
  }

  bool drainSerial = true; ///< true：模拟串口把发送缓冲区的数据发出去

  /**
   * @brief 推进 1 ms：先推进虚拟时钟，再运行到期的周期任务。
   */
  void step() {
    if (drainSerial && serial.freeBytes < 64) serial.freeBytes = 64;
    mock::advanceMs(1);
    while (osa::taskRunOnce()) {
    }
  }

  /**
   * @brief 推进指定的时间。
   * @param[in] ms 时长，单位 ms。
   */
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) step();
  }

  /**
   * @brief 运行到条件成立为止。
   * @param[in] condition 条件函数。
   * @param[in] timeout_ms 超时时间，单位 ms。
   * @return 条件成立时返回 true；超时返回 false。
   */
  bool runUntil(bool (*condition)(), uint32_t timeout_ms) {
    for (uint32_t i = 0; i < timeout_ms; ++i) {
      if (condition()) return true;
      step();
    }
    return condition();
  }

  /**
   * @brief 运行到进入指定的状态。
   * @param[in] target 目标状态。
   * @param[in] timeout_ms 超时时间，单位 ms。
   * @return 进入目标状态时返回 true；超时返回 false。
   */
  bool runUntilState(RobotState target, uint32_t timeout_ms = 30000) {
    g_target = target;
    return runUntil(&RobotRig::stateReached, timeout_ms);
  }

  /**
   * @brief 上电之后运行到待命状态。
   * @return 进入待命状态时返回 true；超时返回 false。
   */
  bool toStandby() {
    if (!runUntilState(RobotState::Standby, 2000)) return false;
    // 状态切换后的下一个周期才执行进入动作（停车、工作臂转到行驶姿态），
    // 等进入动作执行完、工作臂到位之后才算真正进入待命
    run(60);
    for (uint32_t i = 0; i < 1000 && status().bucket == BucketStatus::Moving; ++i) step();
    return true;
  }

  /**
   * @brief 以控制台的身份发出一条调试指令。
   * @param[in] type 指令类型。
   * @param[in] a 第一个参数。
   * @param[in] b 第二个参数。
   * @param[in] c 第三个参数。
   * @param[in] d 第四个参数。
   * @return 指令被接受时返回 true。
   */
  bool command(CmdType type, int32_t a = 0, int32_t b = 0, int32_t c = 0, int32_t d = 0) {
    Command cmd = {type, CmdSource::Console, {a, b, c, d}};
    CommandResult result = {false, RejectReason::None};
    bool ok = api().command(cmd, result);
    lastReject = result.reason;
    return ok;
  }

  RejectReason lastReject = RejectReason::None;

  static RobotState g_target;
  /**
   * @brief 判断是否已经进入目标状态。
   * @return 当前状态等于 g_target 时返回 true。
   */
  static bool stateReached() { return current->state() == g_target; }
};