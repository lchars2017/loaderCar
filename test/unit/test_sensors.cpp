/**
 * @file test/unit/test_sensors.cpp
 * @brief 新增传感器的单元测试：两路超声波配对、姿态估计、航向融合、距离和相对角对位。
 */
#include <math.h>
#include <stdio.h>
#include <string>

#include "app/heading_fusion.h"
#include "config/calib.h"
#include "config/config.h"
#include "control/detection/stereo_range.h"
#include "control/perception/attitude.h"
#include "control/perception/perception.h"
#include "mock/mock_hal.h"
#include "support/robot_rig.h"
#include "test/framework/test.h"

namespace {

/** @brief 两路模拟超声波当前的距离（mm），负数表示没有回波。 */
double g_left_mm = 1000;
double g_right_mm = 1000;

/** @brief 左路模拟超声波的回调。 @return 左路的距离。 */
double leftDistance() { return g_left_mm; }
/** @brief 右路模拟超声波的回调。 @return 右路的距离。 */
double rightDistance() { return g_right_mm; }

/** @brief 模拟 MPU6050 的输出。 */
struct ImuScript {
  int16_t gyro_z = 0;        ///< z 轴角速度，mrad/s
  int16_t accel[3] = {0, 0, 1000};  ///< 加速度，mg
  bool fail = false;         ///< true：读取失败
};
ImuScript g_imu;

/**
 * @brief 模拟 MPU6050 的读取回调。
 * @param[out] s 写入的采样。
 * @return 读取成功时返回 true。
 */
bool fetchImu(hal::ImuSample& s) {
  if (g_imu.fail) return false;
  s.t_us = mock::nowUs();
  s.gyro_mrad_s[0] = 0;
  s.gyro_mrad_s[1] = 0;
  s.gyro_mrad_s[2] = g_imu.gyro_z;
  for (int i = 0; i < 3; ++i) s.accel_mg[i] = g_imu.accel[i];
  return true;
}

/** @brief 两路测距的测试环境。 */
struct StereoRig {
  mock::RangeSensor sensor_l;  ///< 左路传感器
  mock::RangeSensor sensor_r;  ///< 右路传感器
  RangeProbe probe_l;          ///< 左路探测接口
  RangeProbe probe_r;          ///< 右路探测接口
  StereoRange stereo;          ///< 配对
  uint32_t now_ms = 0;         ///< 虚拟时钟

  StereoRig() : probe_l(sensor_l), probe_r(sensor_r), stereo(probe_l, probe_r) {
    cfg::defaults();
    mock::setTimeUs(0);
    g_left_mm = 1000;
    g_right_mm = 1000;
    sensor_l.distance = &leftDistance;
    sensor_r.distance = &rightDistance;
    stereo.begin();
  }

  /**
   * @brief 推进一段时间，每 60 ms 推进一次（两路交替，每路 120 ms 测量一次）。
   * @param[in] ms 时长，单位 ms。
   */
  void run(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 60) {
      now_ms += 60;
      mock::advanceMs(60);
      stereo.update(now_ms);
    }
  }
};

/** @brief 姿态估计的测试环境。 */
struct AttitudeRig {
  mock::Imu imu;              ///< 模拟的 MPU6050
  AttitudeEstimator attitude; ///< 被测的姿态估计器
  uint32_t now_ms = 0;        ///< 虚拟时钟

  AttitudeRig() : attitude(imu) {
    cfg::defaults();
    mock::setTimeUs(0);
    g_imu = ImuScript();
    imu.fetch = &fetchImu;
    attitude.begin();
  }

  /**
   * @brief 每隔 20 ms 更新一次。
   * @param[in] count 更新的次数。
   * @param[in] wheel_heading_rad 编码器航向，rad。
   */
  void run(uint32_t count, float wheel_heading_rad = 0.0f) {
    for (uint32_t i = 0; i < count; ++i) {
      now_ms += 20;
      mock::advanceMs(20);
      attitude.update(now_ms, wheel_heading_rad);
    }
  }
};

/** @brief 航向可以由测试代码设置的车轮里程计。 */
class ScriptedOdometry : public IOdometry {
 public:
  /** @brief 构造。 @param[in] x 初始位置的 x，mm。 */
  explicit ScriptedOdometry(float x) : x_mm_(x) {}
  /** @brief 不做积分，只记录调用次数。 */
  void update(uint32_t, int32_t, int32_t) override { ++updates; }
  /** @brief 返回设定的位姿。 */
  Pose pose() const override { return Pose{x_mm_, 0.0f, wheel_heading_}; }
  /** @brief 不做任何事。 */
  void reset(const Pose&) override {}

  float wheel_heading_ = 0.0f;  ///< 车轮里程计给出的航向角，rad
  uint32_t updates = 0;         ///< update() 被调用的次数

 private:
  float x_mm_;
};

}  // namespace

// ---------------------------------------------------------------------------
// AttitudeEstimator
// ---------------------------------------------------------------------------
TEST(attitude, uses_calibrated_level_zero_and_gyro_bias) {
  AttitudeRig r;
  cal::defaults();
  CHECK(cal::set(cal::Id::imu_pitch_zero_deg10, 30));
  CHECK(cal::set(cal::Id::imu_roll_zero_deg10, -15));
  CHECK(cal::set(cal::Id::imu_gyro_bias_mrad_s, 25));
  // IMU 安装成俯仰 +3°、横滚 -1.5°；静止水平时加速度计看到的就是这个重力方向
  g_imu.accel[0] = -52;
  g_imu.accel[1] = -26;
  g_imu.accel[2] = 999;
  g_imu.gyro_z = 25;
  r.run(200);
  Attitude a = r.attitude.attitude();
  CHECK_NEAR(0.0, a.pitch_deg10, 2.0);
  CHECK_NEAR(0.0, a.roll_deg10, 2.0);
  CHECK_NEAR(0.0, a.rate_mrad_s, 2.0);
  cal::defaults();
}

TEST(attitude, freezes_tilt_when_acceleration_is_large) {
  AttitudeRig r;
  g_imu.accel[0] = -52;
  g_imu.accel[1] = 0;
  g_imu.accel[2] = 999;
  r.run(100);
  int16_t before = r.attitude.attitude().pitch_deg10;
  // 模长远离 1 g：认为正在加减速/受冲击，倾角保持不变
  g_imu.accel[0] = -1200;
  g_imu.accel[2] = 0;
  r.run(100);
  CHECK_EQ(before, r.attitude.attitude().pitch_deg10);
}

// ---------------------------------------------------------------------------
// StereoRange
// ---------------------------------------------------------------------------
TEST(stereo, sensors_are_triggered_alternately) {
  StereoRig r;
  r.run(600);  // 10 次推进
  // 同一时刻只触发一路，两路交替：每路每 120 ms 测量一次，600 ms 内每路 5 次
  CHECK_EQ(5u, r.sensor_l.triggers);
  CHECK_EQ(5u, r.sensor_r.triggers);
  // 第一次推进的是左路：左路比右路多触发一次或者相等
  CHECK(r.sensor_l.triggers >= r.sensor_r.triggers);
}

TEST(stereo, angle_from_distance_difference) {
  StereoRig r;
  g_left_mm = 1000;
  g_right_mm = 1030;  // 右路比左路远 30 mm，基线 200 mm：相对角 atan(30/200) ≈ 8.5°
  r.run(500);
  CHECK(r.stereo.angleValid());
  CHECK_NEAR(85.0, r.stereo.angleDeg10(), 2.0);  // 顺时针偏转为正
  CHECK_NEAR(1015.0, r.stereo.distanceMm(), 2.0);
  g_right_mm = 970;  // 右路比左路近 30 mm：逆时针偏转
  r.run(1500);  // 等低通滤波稳定
  CHECK(r.stereo.angleValid());
  CHECK_NEAR(-85.0, r.stereo.angleDeg10(), 8.0);
}

TEST(stereo, calibrated_geometry_returns_body_center_distance) {
  StereoRig r;
  cal::defaults();
  // 安装几何：两路都在车体中心前方 130 mm，左右各 100 mm，平行安装。
  CHECK(cal::set(cal::Id::range_l_fwd_mm, 130));
  CHECK(cal::set(cal::Id::range_r_fwd_mm, 130));
  CHECK(cal::set(cal::Id::range_l_lat_mm, 100));
  CHECK(cal::set(cal::Id::range_r_lat_mm, -100));
  CHECK(cal::set(cal::Id::range_l_yaw_deg10, 0));
  CHECK(cal::set(cal::Id::range_r_yaw_deg10, 0));
  CHECK(cal::set(cal::Id::range_l_scale_pm, 1000));
  CHECK(cal::set(cal::Id::range_r_scale_pm, 1000));

  // 车体中心到墙 500 mm、相对角 10° 时，两路的理论距离
  g_left_mm = 360;
  g_right_mm = 395;
  r.run(1500);
  CHECK(r.stereo.angleValid());
  CHECK_NEAR(100.0, r.stereo.angleDeg10(), 5.0);
  CHECK_NEAR(500.0, r.stereo.distanceMm(), 3.0);
  cal::defaults();
}

TEST(stereo, angle_is_invalid_when_sensors_disagree) {
  StereoRig r;
  // 距离差超过上限：两路看到的不是同一个参考面
  g_left_mm = 500;
  g_right_mm = 900;
  r.run(500);
  CHECK(!r.stereo.angleValid());
  // 平均距离仍然可以使用
  CHECK_NEAR(700.0, r.stereo.distanceMm(), 2.0);

  // 一路没有回波
  g_right_mm = -1;
  r.run(1500);  // 右路连续 10 次以上没有回波
  CHECK(!r.stereo.angleValid());
  CHECK_NEAR(500.0, r.stereo.distanceMm(), 2.0);  // 回退到单路距离

  StereoReading s = readStereo(r.stereo);
  CHECK(s.distance_valid);
  CHECK(!s.angle_valid);
  CHECK(!r.stereo.isHealthy(r.now_ms));  // 右路连续无回波
}

// ---------------------------------------------------------------------------
// AttitudeEstimator
// ---------------------------------------------------------------------------
TEST(attitude, calibration_removes_gyro_bias) {
  AttitudeRig r;
  g_imu.gyro_z = 30;  // 静止时陀螺仪输出 30 mrad/s 的零偏
  CHECK(r.attitude.calibrate());
  CHECK_EQ(30, cfg::get(cfg::Id::imu_gyro_bias_z_mrad_s));  // 零偏写入配置表
  r.run(3);
  CHECK_EQ(0, r.attitude.attitude().rate_mrad_s);
  r.run(50);
  CHECK_NEAR(0.0, r.attitude.headingRad(), 1e-4);  // 没有漂移
}

TEST(attitude, heading_integrates_gyro) {
  AttitudeRig r;
  g_imu.gyro_z = 130;  // 每秒转 0.13 rad
  r.run(50);           // 1 s
  CHECK(r.attitude.attitude().imu_used);
  CHECK(r.attitude.healthy(r.now_ms));
  // 积分得到约 0.13 rad；编码器航向是 0，每秒把它往回拉 2%
  CHECK_NEAR(0.117, r.attitude.headingRad(), 0.01);
}

TEST(attitude, wheel_heading_corrects_drift_slowly) {
  AttitudeRig r;
  r.run(1);  // 第一次更新以编码器航向（0）为起点
  g_imu.gyro_z = 0;  // 陀螺仪没有输出，编码器航向是 0.5 rad
  r.run(250, 0.5f);  // 5 s
  float heading = r.attitude.headingRad();
  // 每秒向编码器航向靠近 2%：5 s 后走过了大约 10%（0.5 × (1 − e^−0.1) ≈ 0.048）
  CHECK(heading > 0.03f && heading < 0.08f);
}

TEST(attitude, falls_back_to_wheel_heading_when_imu_fails) {
  AttitudeRig r;
  r.run(10);
  CHECK(r.attitude.attitude().imu_used);
  g_imu.fail = true;
  r.run(4, 0.3f);
  CHECK(r.attitude.attitude().imu_used);  // 偶尔失败一次不算失效
  r.run(2, 0.3f);
  CHECK(!r.attitude.attitude().imu_used);
  CHECK(!r.attitude.healthy(r.now_ms));
  CHECK_NEAR(0.3, r.attitude.headingRad(), 1e-4);  // 航向来自编码器
  // 传感器恢复之后重新使用陀螺仪
  g_imu.fail = false;
  r.run(1, 0.3f);
  CHECK(r.attitude.attitude().imu_used);
}

TEST(attitude, impossible_rate_is_treated_as_failure) {
  AttitudeRig r;
  g_imu.gyro_z = 9000;  // 超出 ±250 °/s 的量程
  r.run(6);
  CHECK(!r.attitude.attitude().imu_used);
}

TEST(attitude, tilt_from_gravity_and_ramp_detection) {
  AttitudeRig r;
  g_imu.accel[0] = -342;  // 车头上仰 20°：重力在 x 轴上的分量是 −sin(20°) g
  g_imu.accel[2] = 940;
  r.run(1);
  CHECK(!r.attitude.attitude().on_ramp);  // 刚开始滤波，倾角还很小
  r.run(200);
  CHECK_NEAR(200.0, r.attitude.attitude().pitch_deg10, 15.0);
  CHECK(r.attitude.attitude().on_ramp);  // 超过配置的 8° 阈值
  CHECK_EQ(0, r.attitude.attitude().roll_deg10);
}

// ---------------------------------------------------------------------------
// HeadingFusionOdometry
// ---------------------------------------------------------------------------
TEST(fusion, heading_comes_from_gyro_and_position_from_wheels) {
  cfg::defaults();
  mock::setTimeUs(0);
  mock::Imu imu;
  imu.fetch = &fetchImu;
  g_imu = ImuScript();
  g_imu.gyro_z = 100;  // 陀螺仪：每秒转 0.1 rad
  AttitudeEstimator attitude(imu);
  attitude.begin();
  ScriptedOdometry wheels(250.0f);  // 车轮里程计：位置 250 mm，航向 0
  HeadingFusionOdometry fusion(attitude);
  fusion.setWheels(&wheels);
  fusion.begin();
  for (uint32_t i = 0; i < 100; ++i) {  // 2 s
    mock::advanceMs(20);
    fusion.update(mock::nowUs(), 0, 0);
  }
  Pose p = fusion.pose();
  CHECK_EQ(250.0, p.x_mm);  // 位置来自车轮里程计
  // 航向来自陀螺仪：2 s 转过 0.2 rad，编码器航向（0）每秒往回拉 2%
  CHECK_NEAR(0.196, p.theta_rad, 0.01);
  CHECK_EQ(100u, wheels.updates);
}

// ---------------------------------------------------------------------------
// StereoAlignController
// ---------------------------------------------------------------------------
TEST(align, distance_and_angle_outputs) {
  cfg::defaults();
  StereoAlignController c;
  c.setTarget(200);
  int16_t v = 0;
  int16_t omega = 0;

  // 距离 400 mm：以最低速度靠近；顺时针偏了 5°：要逆时针转回去
  c.update(true, 400, true, 50, v, omega);
  CHECK_EQ(60, v);
  CHECK(omega > 0);
  // 比例系数是 2 /s：5° → 10°/s ≈ 175 mrad/s
  CHECK_NEAR(175.0, omega, 8.0);

  // 相对角在死区内（默认 3°）：不输出角速度
  c.update(true, 400, true, 20, v, omega);
  CHECK_EQ(0, omega);
  CHECK(c.angleSettled());

  // 相对角无效：只做距离对位
  c.update(false, 400, true, 0, v, omega);
  CHECK_EQ(60, v);
  CHECK_EQ(0, omega);
  CHECK(!c.angleSettled());

  // 距离和角度都到位
  c.update(true, 205, true, 10, v, omega);
  CHECK_EQ(0, v);
  CHECK(c.settled(false));
  CHECK(c.settled(true));
  // 角度无效时不允许认为「带角度的对位」已经完成
  c.update(false, 205, true, 0, v, omega);
  CHECK(c.settled(false));
  CHECK(!c.settled(true));
}

// ---------------------------------------------------------------------------
// 整车：姿态传感器的自检和失效处理
// ---------------------------------------------------------------------------
TEST(api, imu_reports_in_status_and_calib_command) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.status().imu_healthy);
  CHECK(r.status().heading_from_imu);
  r.pitchDeg10 = 150;  // 上到 15° 的坡道
  r.run(6000);
  CHECK(r.status().on_ramp);
  CHECK(!r.hasFault());  // 姿态传感器正常时，在坡道上不报告故障
  CHECK(r.command(CmdType::CalibrateImu));
}

TEST(api, broken_imu_fails_selfcheck) {
  RobotRig r;
  r.imuBroken = true;
  r.run(1500);
  CHECK_EQ(static_cast<int>(RobotState::Fault), static_cast<int>(r.state()));
  CHECK_EQ(static_cast<int>(ErrorCode::SelfCheck), static_cast<int>(r.fault()));
}

TEST(api, imu_lost_on_ramp_is_a_fault) {
  RobotRig r;
  CHECK(r.toStandby());
  r.pitchDeg10 = 150;
  r.run(6000);  // 加速度计滤波之后，认为在坡道上
  CHECK(r.status().on_ramp);
  CHECK(r.command(CmdType::StartMission));
  r.imuBroken = true;
  r.run(500);
  CHECK_EQ(static_cast<int>(ErrorCode::ImuLost), static_cast<int>(r.fault()));
  CHECK_EQ(0, r.left.power);
}

TEST(api, imu_lost_on_flat_ground_slows_down) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::DriveOpenLoop, 200, 0));
  r.run(1000);
  CHECK_EQ(200, r.status().v_mm_s);
  r.imuBroken = true;
  r.run(2000);
  CHECK(!r.hasFault());
  CHECK_EQ(100, r.status().v_mm_s);  // 航向改用编码器，车速减半
  CHECK(!r.status().heading_from_imu);
}
