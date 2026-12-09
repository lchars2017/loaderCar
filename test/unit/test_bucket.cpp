/**
 * @file test/unit/test_bucket.cpp
 * @brief 料斗控制的单元测试：限位、同步插补、启动错峰、超时。
 */
#include "config/config.h"
#include "control/bucket/bucket_controller.h"
#include "mock/mock_hal.h"
#include "test/framework/test.h"

namespace {

/** @brief 工作臂测试环境：4 个模拟舵机和一个控制器。 */
struct Rig {
  mock::Servo servos[4];
  // 指针数组必须在声明处初始化：成员初始化列表中的 bucket(servoPtr) 先于构造函数体执行
  hal::PwmServo* servoPtr[4] = {&servos[0], &servos[1], &servos[2], &servos[3]};
  BucketController bucket;
  uint32_t now_ms = 0;

  /** @brief 装配测试环境，并让工作臂回到行驶姿态。 */
  Rig() : bucket(servoPtr) {
    cfg::defaults();
    bucket.begin();
  }

  /** @brief 运行一个控制周期（20 ms）。 */
  void tick() {
    now_ms += 20;
    bucket.update(now_ms);
  }

  /**
   * @brief 运行指定的时间。
   * @param[in] ms 时长，单位 ms，按 20 ms 的周期取整。
   */
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms / 20; ++i) tick();
  }

  /**
   * @brief 读取当前的指令角度。
   * @param[out] p 四个关节的角度，单位 0.1°。
   */
  void joints(BucketPose& p) const { bucket.joints(p); }
};

const int16_t kDump[4] = {1600, 900, 1700, 900};  // 预设姿态「卸货」的默认值

}  // namespace

TEST(bucket, begin_puts_arm_in_travel_pose) {
  Rig r;
  CHECK(r.servos[0].begun && r.servos[1].begun && r.servos[2].begun && r.servos[3].begun);
  // 行驶姿态的角度是 0，对应最小脉宽
  CHECK_EQ(500, r.servos[0].homeUs);
  CHECK_EQ(500, r.servos[3].homeUs);
  BucketPose p;
  r.bucket.joints(p);
  for (uint8_t j = 0; j < 4; ++j) CHECK_EQ(0, p[j]);
  CHECK(r.bucket.isIdle());
  CHECK(r.bucket.atPose(PoseId::Travel, 0));
}

TEST(bucket, angle_to_pulse_is_linear) {
  cfg::defaults();
  // 关节的行程是 0～1800（0.1°），对应脉宽 500～2500 µs
  CHECK_EQ(500, bucketAngleToUs(0, 0));
  CHECK_EQ(1500, bucketAngleToUs(0, 900));
  CHECK_EQ(2500, bucketAngleToUs(0, 1800));
}

TEST(bucket, limits_clamp_commanded_angle) {
  Rig r;
  const BucketPose target = {9999, -9999, 500, 700};
  CHECK(r.bucket.moveToCustom(target, 5000));
  r.run(8000);
  CHECK_EQ(static_cast<int>(BucketStatus::Done), static_cast<int>(r.bucket.status()));
  BucketPose p;
  r.bucket.joints(p);
  CHECK_EQ(1800, p[0]);  // 最大角度
  CHECK_EQ(0, p[1]);     // 最小角度
  CHECK_EQ(500, p[2]);
  CHECK_EQ(700, p[3]);
  // 超出限位的角度不会产生超出脉宽范围的脉冲
  for (uint8_t j = 0; j < 4; ++j) CHECK(r.servos[j].lastUs >= 500 && r.servos[j].lastUs <= 2500);
}

TEST(bucket, joints_move_together_and_respect_speed_limit) {
  Rig r;
  CHECK(r.bucket.moveTo(PoseId::Dump, 0));
  CHECK_EQ(static_cast<int>(BucketStatus::Moving), static_cast<int>(r.bucket.status()));

  int32_t max_step = 0;  // 一个周期内角度变化量的最大值（0.1°）
  bool delayed_joint_waited = true;
  while (r.bucket.status() == BucketStatus::Moving && r.now_ms < 10000) {
    BucketPose prev;
    r.bucket.joints(prev);
    r.tick();
    BucketPose now;
    r.bucket.joints(now);
    if (r.now_ms <= 120) delayed_joint_waited = delayed_joint_waited && now[2] == 0;
    for (uint8_t j = 0; j < 4; ++j) {
      int32_t step = static_cast<int32_t>(now[j]) - prev[j];
      if (step < 0) step = -step;
      if (step > max_step) max_step = step;
    }
  }
  CHECK_EQ(static_cast<int>(BucketStatus::Done), static_cast<int>(r.bucket.status()));

  // 四个关节同时到达终点
  BucketPose p;
  r.bucket.joints(p);
  for (uint8_t j = 0; j < 4; ++j) CHECK_EQ(kDump[j], p[j]);
  CHECK(r.bucket.atPose(PoseId::Dump, 0));
  CHECK(!r.bucket.atPose(PoseId::Travel, 30));
  // 限速 60°/s：平滑曲线的峰值速度下，每个周期（20 ms）最多转过 1.2°，即 12 个 0.1°；
  // 整数查表的截断误差会带来 1～2 个单位的抖动
  CHECK(max_step <= 14);
  // 启动错峰：小臂之后启动的两个关节（延时 120 ms、180 ms）在 120 ms 之前没有动
  CHECK(delayed_joint_waited);
  // 运动时间由最慢的关节决定：1700 × 1.57 / 600 + 120 ≈ 4568 ms
  CHECK(r.now_ms >= 4560 && r.now_ms <= 4600);
  // 舵机收到了终点对应的脉宽
  CHECK_EQ(2277, r.servos[0].lastUs);  // 500 + 1600 × 2000 / 1800
}

TEST(bucket, command_is_refused_while_moving) {
  Rig r;
  CHECK(r.bucket.moveTo(PoseId::Lift, 0));
  CHECK(!r.bucket.moveTo(PoseId::Dump, 0));  // 上一个动作还没有结束
  r.run(8000);
  CHECK_EQ(static_cast<int>(BucketStatus::Done), static_cast<int>(r.bucket.status()));
  CHECK(r.bucket.atPose(PoseId::Lift, 0));  // 第二个指令没有生效
}

TEST(bucket, timeout_keeps_current_angles) {
  Rig r;
  CHECK(r.bucket.moveTo(PoseId::Dump, 10));  // 时限只有 10 ms
  r.run(100);
  CHECK_EQ(static_cast<int>(BucketStatus::Failed), static_cast<int>(r.bucket.status()));
  // 超时后保持当前角度，不再写舵机
  BucketPose frozen;
  r.bucket.joints(frozen);
  uint32_t writes = r.servos[0].writes;
  r.run(6000);
  BucketPose p;
  r.bucket.joints(p);
  for (uint8_t j = 0; j < 4; ++j) CHECK_EQ(frozen[j], p[j]);
  CHECK_EQ(writes, r.servos[0].writes);
}

TEST(bucket, default_time_limit_is_used_when_zero) {
  Rig r;
  cfg::set(cfg::Id::bucket_move_timeout_ms, 100);  // 配置表允许的最小时限
  CHECK(r.bucket.moveTo(PoseId::Dump, 0));         // 时限为 0：用配置表中的默认值
  r.run(200);
  CHECK_EQ(static_cast<int>(BucketStatus::Failed), static_cast<int>(r.bucket.status()));
}

TEST(bucket, hold_stops_motion) {
  Rig r;
  r.bucket.moveTo(PoseId::Dump, 0);
  r.run(500);
  r.bucket.hold();
  CHECK(r.bucket.isIdle());
  BucketPose frozen;
  r.bucket.joints(frozen);
  CHECK(frozen[0] > 0 && frozen[0] < 1600);
  r.run(1000);
  BucketPose p;
  r.bucket.joints(p);
  for (uint8_t j = 0; j < 4; ++j) CHECK_EQ(frozen[j], p[j]);
}

TEST(bucket, pose_already_reached_finishes_at_once) {
  Rig r;
  CHECK(r.bucket.moveTo(PoseId::Travel, 0));  // 已经在行驶姿态
  r.tick();
  r.tick();
  CHECK_EQ(static_cast<int>(BucketStatus::Done), static_cast<int>(r.bucket.status()));
}

TEST(bucket, debug_pulse_freezes_and_releases) {
  Rig r;
  CHECK(r.bucket.debugPulse(0, 1500, r.now_ms, 200));
  CHECK(r.bucket.debugActive());
  CHECK_EQ(1500, r.servos[0].lastUs);

  // 调试期间暂停插补，舵机保持调试脉宽
  BucketPose p;
  r.bucket.joints(p);
  CHECK_EQ(bucketUsToAngle(0, 1500), p[0]);
  r.run(100);
  CHECK(r.bucket.debugActive());
  CHECK_EQ(1500, r.servos[0].lastUs);

  // 超时后解除覆盖，但不改写舵机
  r.run(200);
  CHECK(!r.bucket.debugActive());
  CHECK_EQ(1500, r.servos[0].lastUs);

  // 正常的动作会取消调试覆盖
  CHECK(r.bucket.debugPulse(1, 1500, r.now_ms, 1000));
  BucketPose target;
  r.bucket.joints(target);
  target[1] = 900;
  CHECK(r.bucket.moveToCustom(target, 0));
  CHECK(!r.bucket.debugActive());
}
