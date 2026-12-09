/**
 * @file test/unit/test_calib_api.cpp
 * @brief 标定会话的集成测试：命令互锁、超声采样/求解、IMU 水平零位、机械臂标记。
 */
#include "app/calibration/calibration_manager.h"
#include "config/calib.h"
#include "support/robot_rig.h"
#include "test/framework/test.h"

TEST(calib_api, range_session_collects_and_solves) {
  RobotRig r;
  CHECK(r.toStandby());
  cal::defaults();

  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangeStart)));
  CHECK_EQ(static_cast<int>(CalSession::Range),
           static_cast<int>(r.api().calibrationSession()));

  // fixedDistance 模式直接给出两路距离；tape 减距离就是有效前向偏移。
  const int16_t tapes[3] = {430, 630, 830};
  const double distances[3] = {300, 500, 700};
  for (uint8_t i = 0; i < 3; ++i) {
    r.fixedDistance = distances[i];
    r.fixedAngleDeg10 = 0;
    CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangePoint), tapes[i], 0));
    r.run(2100);
  }
  CHECK_EQ(3, r.api().calibrationPoints());
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangeSolve)));
  CHECK(cal::valid(cal::Category::RangeForward));
  CHECK_NEAR(130.0, cal::get(cal::Id::range_l_fwd_mm), 2.0);
  CHECK_NEAR(130.0, cal::get(cal::Id::range_r_fwd_mm), 2.0);
  cal::defaults();
}

TEST(calib_api, imu_level_records_mounting_zero) {
  RobotRig r;
  CHECK(r.toStandby());
  cal::defaults();
  r.pitchDeg10 = 30;  // 安装俯仰 3°
  r.imuYawScale = 1.0;
  r.imuBroken = false;

  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ImuLevel)));
  r.run(2100);
  CHECK_EQ(static_cast<int>(CalSession::None), static_cast<int>(r.api().calibrationSession()));
  CHECK(cal::valid(cal::Category::ImuLevel));
  CHECK_NEAR(30.0, cal::get(cal::Id::imu_pitch_zero_deg10), 2.0);
  cal::defaults();
}

TEST(calib_api, arm_marks_and_solve) {
  RobotRig r;
  CHECK(r.toStandby());
  cal::defaults();

  const uint16_t pulses[3] = {1000, 1500, 2000};
  const int16_t angles[3] = {0, 900, 1800};
  for (uint8_t i = 0; i < 3; ++i) {
    CHECK(r.command(CmdType::SetServoPulse, 0, pulses[i], 5000));
    CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ArmMark), 0, angles[i]));
  }
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ArmSolve), 0));
  CHECK(cal::valid(cal::Category::ArmJ0));
  CHECK_EQ(1000, cal::get(cal::Id::arm_j0_us_min));
  CHECK_EQ(2000, cal::get(cal::Id::arm_j0_us_max));
  CHECK_EQ(0, cal::get(cal::Id::arm_j0_angle_min_deg10));
  CHECK_EQ(1800, cal::get(cal::Id::arm_j0_angle_max_deg10));
  cal::defaults();
}

TEST(calib_api, pose_mark_save_ground_and_scoop) {
  RobotRig r;
  CHECK(r.toStandby());
  cal::defaults();

  const uint16_t pulses[4] = {1000, 1200, 1400, 1600};
  for (uint8_t j = 0; j < 4; ++j) {
    CHECK(r.command(CmdType::SetServoPulse, j, pulses[j], 5000));
    CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::PoseMark), 1, j));
  }
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::PoseSave), 1));
  CHECK(cal::valid(cal::Category::ArmPoses));

  BucketPose pose;
  BucketController::poseAngles(PoseId::ScoopReady, pose);
  CHECK_EQ(450, pose[0]);
  CHECK_EQ(630, pose[1]);
  CHECK_EQ(810, pose[2]);
  CHECK_EQ(990, pose[3]);

  // 当前姿态就是上面最后设置的四个关节角
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ArmGround)));
  BucketController::poseAngles(PoseId::ScoopDown, pose);
  CHECK_EQ(450, pose[0]);
  CHECK_EQ(630, pose[1]);
  CHECK_EQ(810, pose[2]);
  CHECK_EQ(990, pose[3]);

  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ScoopSet), 200));
  CHECK(cal::valid(cal::Category::ArmScoop));
  CHECK_EQ(200, cal::get(cal::Id::arm_scoop_forward_mm));
  cal::defaults();
}

TEST(calib_api, calibration_start_is_refused_while_driving) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::DriveStraight, 1000, 100));
  CHECK(!r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangeStart)));
  CHECK(!r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ImuLevel)));
  r.command(CmdType::Halt);
}

TEST(calib_api, abort_and_stop_clear_session) {
  RobotRig r;
  CHECK(r.toStandby());
  cal::defaults();
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangeStart)));
  CHECK_EQ(static_cast<int>(CalSession::Range),
           static_cast<int>(r.api().calibrationSession()));
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::Abort)));
  CHECK_EQ(static_cast<int>(CalSession::None),
           static_cast<int>(r.api().calibrationSession()));

  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::ImuLevel)));
  r.command(CmdType::Halt);
  CHECK_EQ(static_cast<int>(CalSession::None),
           static_cast<int>(r.api().calibrationSession()));
}