/**
 * @file test/unit/test_perception.cpp
 * @brief 感知算法的单元测试：地标检测、位姿推算、距离对位。
 */
#include "config/config.h"
#include "control/perception/perception.h"
#include "test/framework/test.h"

namespace {

const float kPi = 3.14159265f;

/**
 * @brief 构造一个正常的距离读数。
 * @param[in] mm 距离，单位 mm。
 * @param[in] t_ms 采样时刻，单位 ms。
 * @return 读数，质量为 RangeQuality::Good。
 */
RangeReading reading(uint16_t mm, uint32_t t_ms) {
  RangeReading r = {mm, RangeQuality::Good, t_ms};
  return r;
}

}  // namespace

TEST(landmark, reach_wall_with_hysteresis) {
  cfg::defaults();
  LandmarkDetector d;
  d.reset();
  d.setWallTarget(200);
  uint32_t t = 1000;

  // 距离大于目标值：没有事件
  CHECK_EQ(static_cast<int>(Landmark::None), static_cast<int>(d.update(reading(260, t), reading(260, t), 0)));
  // 距离不大于目标值：到达墙面
  ++t;
  CHECK_EQ(static_cast<int>(Landmark::ReachWall), static_cast<int>(d.update(reading(200, t), reading(200, t), 0)));
  // 在阈值附近（小于目标值 + 回差 15 mm）不反复触发
  ++t;
  CHECK_EQ(static_cast<int>(Landmark::None), static_cast<int>(d.update(reading(210, t), reading(210, t), 0)));
  ++t;
  CHECK_EQ(static_cast<int>(Landmark::None), static_cast<int>(d.update(reading(199, t), reading(199, t), 0)));
  // 距离回到目标值 + 回差之外：重新武装
  ++t;
  CHECK_EQ(static_cast<int>(Landmark::None), static_cast<int>(d.update(reading(215, t), reading(215, t), 0)));
  ++t;
  CHECK_EQ(static_cast<int>(Landmark::ReachWall), static_cast<int>(d.update(reading(200, t), reading(200, t), 0)));
}

TEST(landmark, wall_target_zero_disables_detection) {
  cfg::defaults();
  LandmarkDetector d;
  d.reset();
  CHECK_EQ(static_cast<int>(Landmark::None), static_cast<int>(d.update(reading(50, 1), reading(50, 1), 0)));
}

TEST(landmark, same_sample_is_processed_once) {
  cfg::defaults();
  LandmarkDetector d;
  d.reset();
  d.setWallTarget(200);
  // 同一个样本反复传入：只在第一次产生事件
  RangeReading r = reading(150, 500);
  CHECK_EQ(static_cast<int>(Landmark::ReachWall), static_cast<int>(d.update(r, r, 0)));
  CHECK_EQ(static_cast<int>(Landmark::None), static_cast<int>(d.update(r, r, 0)));
}

TEST(landmark, jump_is_detected_when_stationary) {
  cfg::defaults();
  LandmarkDetector d;
  d.reset();
  // 静止时距离突然从 500 变成 300
  d.update(reading(500, 10), reading(500, 10), 0);
  CHECK_EQ(static_cast<int>(Landmark::JumpNear), static_cast<int>(d.update(reading(300, 70), reading(300, 70), 0)));
  CHECK_EQ(static_cast<int>(Landmark::JumpFar), static_cast<int>(d.update(reading(500, 130), reading(500, 130), 0)));
}

TEST(landmark, approaching_a_plane_is_not_a_jump) {
  cfg::defaults();
  LandmarkDetector d;
  d.reset();
  d.setWallTarget(0);
  // 以 100 mm/s 接近平面：每个采样周期（60 ms）距离减小 6 mm，
  // 小于跳变阈值（30 mm）加上预期的变化量
  int events = 0;
  for (uint16_t mm = 500; mm > 200; mm -= 6) {
    RangeReading r = reading(mm, static_cast<uint32_t>(mm));
    if (d.update(r, r, 100) != Landmark::None) ++events;
  }
  CHECK_EQ(0, events);

  // 同样的车速下，距离突然减小 60 mm 就是跳变
  RangeReading r1 = reading(200, 1000);
  d.update(r1, r1, 100);
  RangeReading r2 = reading(140, 1060);
  CHECK_EQ(static_cast<int>(Landmark::JumpNear), static_cast<int>(d.update(r2, r2, 100)));
}

TEST(landmark, stuck_while_driving_forward) {
  cfg::defaults();
  LandmarkDetector d;
  d.reset();
  d.setWallTarget(0);
  // 小车正在前进，距离却不再减小
  int stuck_at = -1;
  for (uint32_t i = 0; i < 16; ++i) {
    RangeReading r = reading(300, 1000 + i * 60);
    if (d.update(r, r, 80) == Landmark::Stuck && stuck_at < 0) stuck_at = static_cast<int>(i);
  }
  // 开始前进后先有 5 个样本的预热期（滤波器的滞后），然后连续 5 个样本没有减小时触发，
  // 下标是 11。刚起步时距离还没有变化，不会被误判。
  CHECK_EQ(10, stuck_at);

  // 距离正常减小时不会判定为顶住
  d.reset();
  int events = 0;
  for (uint32_t i = 0; i < 20; ++i) {
    RangeReading r = reading(static_cast<uint16_t>(1000 - 5 * i), 5000 + i * 60);
    if (d.update(r, r, 80) == Landmark::Stuck) ++events;
  }
  CHECK_EQ(0, events);

  // 停车之后重新计数，刚起步时不会误判
  d.reset();
  for (uint32_t i = 0; i < 3; ++i) {
    RangeReading r = reading(300, 9000 + i * 60);
    d.update(r, r, 0);
  }
  CHECK_EQ(0, d.stuckCount());
  RangeReading r = reading(300, 9200);
  d.update(r, r, 80);  // 刚开始前进：只建立基准
  CHECK_EQ(0, d.stuckCount());
}

TEST(pose, correction_along_heading) {
  PoseEstimator est;
  const Pose start = {0.0f, 0.0f, 0.0f};
  est.reset(start);

  // 里程计认为小车在 x = 300 mm；参照物在 x = 1000 mm，测得的距离是 400 mm
  // 修正后：x = 1000 − 400 = 600 mm
  const Pose odom = {300.0f, 0.0f, 0.0f};
  est.update(odom);
  est.correctAlongHeading(1000, 400);
  CHECK_NEAR(600.0, est.pose().x_mm, 0.01);

  // 修正量一直保留：里程计前进到 400 mm 时，位置是 700 mm
  const Pose odom2 = {400.0f, 0.0f, 0.0f};
  est.update(odom2);
  CHECK_NEAR(700.0, est.pose().x_mm, 0.01);
}

TEST(pose, correction_along_y_axis) {
  PoseEstimator est;
  const Pose start = {50.0f, 0.0f, kPi / 2};  // 朝向 y 轴正方向
  est.reset(start);
  const Pose odom = {50.0f, 100.0f, kPi / 2};
  est.update(odom);
  est.correctAlongHeading(2000, 1500);  // y = 2000 − 1500 = 500
  CHECK_NEAR(500.0, est.pose().y_mm, 0.01);
  CHECK_NEAR(50.0, est.pose().x_mm, 0.01);
}

TEST(approach, proportional_output_with_limits) {
  cfg::defaults();
  ApproachController c;
  c.setTarget(200);
  // kp = 0.05 (mm/s)/mm

  // 误差 200 mm → 10 mm/s，低于最低速度 60 mm/s
  CHECK_EQ(60, c.update(400, true));
  CHECK(!c.settled());
  // 误差 2000 mm → 100 mm/s
  CHECK_EQ(100, c.update(2200, true));
  // 误差很大时不超过最高速度 150 mm/s
  CHECK_EQ(150, c.update(9000, true));
  // 超过目标：后退
  CHECK_EQ(-60, c.update(100, true));
  // 死区 ±10 mm
  CHECK_EQ(0, c.update(205, true));
  CHECK(c.settled());
  CHECK_EQ(0, c.update(195, true));
  // 距离无效：停车
  CHECK_EQ(0, c.update(900, false));
}
