/**
 * @file test/unit/test_calib_arm.cpp
 * @brief 工作臂标定测试：脉宽—角度拟合、反向关节和铲斗尖端正运动学。
 */
#include "config/calib.h"
#include "control/bucket/bucket_controller.h"
#include "control/calibration/arm_calib.h"
#include "test/framework/test.h"

TEST(calib_arm, fits_forward_joint) {
  ArmJointPoint marks[3] = {{1000, 0}, {1250, 450}, {1500, 900}};
  ArmJointFit fit;
  CHECK(solveArmJoint(marks, 3, fit));
  CHECK(fit.valid);
  CHECK_EQ(1000, fit.us_min);
  CHECK_EQ(1500, fit.us_max);
  CHECK_EQ(0, fit.angle_min_deg10);
  CHECK_EQ(900, fit.angle_max_deg10);
}

TEST(calib_arm, fits_reversed_joint) {
  // 脉宽增大时角度减小：安装方向相反
  ArmJointPoint marks[3] = {{1000, 1800}, {1500, 900}, {2000, 0}};
  ArmJointFit fit;
  CHECK(solveArmJoint(marks, 3, fit));
  CHECK(fit.valid);
  CHECK_EQ(2000, fit.us_min);  // 最小角度 0 对应 2000 µs
  CHECK_EQ(1000, fit.us_max);  // 最大角度 1800 对应 1000 µs
  CHECK_EQ(0, fit.angle_min_deg10);
  CHECK_EQ(1800, fit.angle_max_deg10);
}

TEST(calib_arm, rejects_insufficient_or_unreachable_marks) {
  ArmJointPoint one[1] = {{1000, 0}};
  ArmJointFit fit;
  CHECK(!solveArmJoint(one, 1, fit));

  // 标记点本身落在 500 µs 之外，不能作为安全端点
  ArmJointPoint outside[2] = {{400, 0}, {500, 900}};
  CHECK(!solveArmJoint(outside, 2, fit));
}

TEST(calib_arm, forward_kinematics) {
  int16_t joints[4] = {0, 0, 0, 0};
  ArmTip tip = bucketTipForward(joints, 150.0f, 120.0f, 100.0f, 20.0f, 60.0f);
  CHECK_NEAR(390.0, tip.x_mm, 0.1);
  CHECK_NEAR(60.0, tip.z_mm, 0.1);

  // 大臂抬起 90°，小臂和铲斗保持相对角
  joints[0] = 900;
  tip = bucketTipForward(joints, 150.0f, 120.0f, 100.0f, 20.0f, 60.0f);
  CHECK_NEAR(20.0, tip.x_mm, 0.1);
  CHECK_NEAR(430.0, tip.z_mm, 0.1);
}

TEST(calib_arm, bucket_uses_calibrated_endpoints_and_poses) {
  cal::defaults();
  CHECK(cal::set(cal::Id::arm_j0_us_min, 800));
  CHECK(cal::set(cal::Id::arm_j0_us_max, 2200));
  CHECK(cal::set(cal::Id::arm_j0_angle_min_deg10, 100));
  CHECK(cal::set(cal::Id::arm_j0_angle_max_deg10, 1700));
  CHECK_EQ(800, bucketAngleToUs(0, 100));
  CHECK_EQ(2200, bucketAngleToUs(0, 1700));
  CHECK_EQ(1500, bucketAngleToUs(0, 900));

  // 标定后的预设姿态优先于配置表
  CHECK(cal::set(cal::Id::pose0_j0_deg10, 200));
  CHECK(cal::set(cal::Id::pose0_j1_deg10, 300));
  CHECK(cal::set(cal::Id::pose0_j2_deg10, 400));
  CHECK(cal::set(cal::Id::pose0_j3_deg10, 500));
  BucketPose pose;
  BucketController::poseAngles(PoseId::Travel, pose);
  CHECK_EQ(200, pose[0]);
  CHECK_EQ(300, pose[1]);
  CHECK_EQ(400, pose[2]);
  CHECK_EQ(500, pose[3]);
  cal::defaults();
}