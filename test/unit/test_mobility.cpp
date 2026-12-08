/**
 * @file test/unit/test_mobility.cpp
 * @brief 行驶与规划的单元测试：差速运动学、速度规划、时间里程计、编码器里程计。
 */
#include <stdio.h>

#include "config/config.h"
#include "control/mobility/mobility.h"
#include "control/mobility/odometry.h"
#include "mock/mock_hal.h"
#include "test/framework/test.h"

namespace {

const float kPi = 3.14159265f;

/** @brief 行驶测试环境：两个模拟电机、时间里程计和移动控制。 */
struct Rig {
  mock::Motor left, right;
  TimeOdometry odom;
  DriveBase base;
  Mobility mobility;

  /** @brief 装配测试环境并应用默认配置。 */
  Rig() : base(left, right, &odom), mobility(base) {
    cfg::defaults();
    mock::setTimeUs(0);
    base.setWheelBaseMm(200);
    base.setMaxSpeed(300);
    base.setAccel(200, 300);
    base.setTurnAccel(360, 360);
    base.setCalib(WheelCalib{80, 1000}, WheelCalib{80, 1000});
    base.begin();
    const Pose origin = {0.0f, 0.0f, 0.0f};
    odom.reset(origin);
    base.update(mock::nowUs());
  }

  /**
   * @brief 以 20 ms 为周期运行一段时间。
   * @param[in] ms 时长，单位 ms。
   */
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms / 20; ++i) tick();
  }

  /** @brief 运行一个控制周期（20 ms）。 */
  void tick() {
    mock::advanceMs(20);
    mobility.update(mock::nowUs());
  }

  /**
   * @brief 以给定的时间间隔运行一步。
   * @param[in] us 时间间隔，单位 µs。
   */
  void stepUs(uint32_t us) {
    mock::advanceUs(us);
    mobility.update(mock::nowUs());
  }

  /**
   * @brief 读取当前朝向。
   * @return 朝向，单位 °。
   */
  float headingDeg() const { return base.pose().theta_rad * 180.0f / kPi; }
};

/** @brief 永远不动的里程计，用来测试超时。 */
class FrozenOdometry : public IOdometry {
 public:
  /** @brief 空操作。 */
  void update(uint32_t, int32_t, int32_t) override {}
  /** @brief 永远返回原点。 @return 原点位姿。 */
  Pose pose() const override { return Pose{0.0f, 0.0f, 0.0f}; }
  /** @brief 空操作。 */
  void reset(const Pose&) override {}
};

}  // namespace

TEST(mobility, straight_wheel_speeds) {
  Rig r;
  r.base.setTarget(200, 0);
  r.run(1000);  // 等到加速度限制结束
  CHECK_EQ(200, r.base.wheelMmS(false));
  CHECK_EQ(200, r.base.wheelMmS(true));
  CHECK_EQ(200, r.base.vMmS());
}

TEST(mobility, turn_in_place_wheel_speeds) {
  Rig r;
  r.base.setTarget(0, 1000);  // ω = 1 rad/s，轮距 200 mm：左右轮 ±100 mm/s
  r.run(1000);
  CHECK_EQ(-100, r.base.wheelMmS(false));
  CHECK_EQ(100, r.base.wheelMmS(true));
  // 原地转向：车体速度为 0
  CHECK_EQ(0, r.base.vMmS());
}

TEST(mobility, arc_wheel_speeds) {
  Rig r;
  r.base.setTarget(200, 1000);  // v = 200 mm/s，ω = 1 rad/s
  r.run(1000);
  CHECK_EQ(100, r.base.wheelMmS(false));
  CHECK_EQ(300, r.base.wheelMmS(true));
}

TEST(mobility, wheel_speed_maps_to_motor_output) {
  Rig r;
  // 轮速 150 mm/s 是最大车速 300 mm/s 的一半：
  // 输出 = 死区补偿 80 + 增益 1000 × 500 / 1000 = 580
  r.base.setTarget(150, 0);
  r.run(1000);
  CHECK_EQ(580, r.left.power);
  CHECK_EQ(580, r.right.power);
  CHECK(r.left.power <= 1000 && r.right.power <= 1000);  // 输出限幅
}

TEST(mobility, motor_output_is_limited) {
  Rig r;
  r.base.setTarget(1000, 0);  // 超过最大车速
  r.run(6000);  // 加速度限制之下需要 5 s 才能达到目标
  CHECK_EQ(1000, r.left.power);
  CHECK_EQ(1000, r.right.power);
}

TEST(mobility, reverse_gives_negative_output) {
  Rig r;
  r.base.setTarget(-150, 0);
  r.run(1000);
  CHECK_EQ(-580, r.left.power);
  CHECK_EQ(-580, r.right.power);
}

TEST(mobility, straight_move_profile) {
  Rig r;
  CHECK_EQ(MoveStatus::Running, r.mobility.driveStraight(1000, 300));

  int16_t max_v = 0;
  float remaining_at_decel = -1.0f;
  bool reached_cruise = false;
  for (uint32_t t = 0; t < 6000; t += 20) {
    r.tick();
    int16_t v = r.base.vMmS();
    if (v > max_v) max_v = v;
    if (v == 300) reached_cruise = true;
    if (reached_cruise && v < 300 && remaining_at_decel < 0.0f) {
      remaining_at_decel = 1000.0f - r.base.pose().x_mm;
    }
    if (r.mobility.isIdle() || r.mobility.status() == MoveStatus::Done) break;
  }
  CHECK_EQ(MoveStatus::Done, r.mobility.status());
  CHECK(reached_cruise);  // 行程足够长，达到了指令车速
  CHECK_EQ(300, max_v);   // 不超过指令车速
  // 开始减速的位置：剩余距离 = v² / (2a) = 300² / 600 = 150 mm
  CHECK_NEAR(150.0, remaining_at_decel, 15.0);
  // 总行程
  CHECK_NEAR(1000.0, r.base.pose().x_mm, 3.0);
  CHECK_NEAR(0.0, r.base.pose().y_mm, 0.5);
  // 停车后电机没有输出
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
}

TEST(mobility, short_move_is_triangular) {
  Rig r;
  r.mobility.driveStraight(50, 300);  // 来不及达到 300 mm/s
  int16_t max_v = 0;
  for (uint32_t t = 0; t < 3000; t += 20) {
    r.tick();
    if (r.base.vMmS() > max_v) max_v = r.base.vMmS();
  }
  CHECK_EQ(MoveStatus::Done, r.mobility.status());
  // 三角形速度曲线的峰值：v = sqrt(2 × 200 × 50 × 300 / 500) ≈ 245 mm/s
  CHECK(max_v < 300);
  CHECK_NEAR(50.0, r.base.pose().x_mm, 3.0);
}

TEST(mobility, reverse_move) {
  Rig r;
  r.mobility.driveStraight(-400, 200);
  r.run(4000);
  CHECK_EQ(MoveStatus::Done, r.mobility.status());
  CHECK_NEAR(-400.0, r.base.pose().x_mm, 3.0);
}

TEST(mobility, turn_in_place) {
  Rig r;
  r.mobility.turnInPlace(900, 120);  // 左转 90°
  r.run(3000);
  CHECK_EQ(MoveStatus::Done, r.mobility.status());
  CHECK_NEAR(90.0, r.headingDeg(), 0.6);
  CHECK_NEAR(0.0, r.base.pose().x_mm, 1.0);
  CHECK_NEAR(0.0, r.base.pose().y_mm, 1.0);
}

TEST(mobility, turn_right_is_negative) {
  Rig r;
  r.mobility.turnInPlace(-900, 120);
  r.run(3000);
  CHECK_EQ(MoveStatus::Done, r.mobility.status());
  CHECK_NEAR(-90.0, r.headingDeg(), 0.6);
}

TEST(mobility, drive_arc) {
  Rig r;
  // 转过 90°，半径 500 mm：终点在 (R sin θ, R (1 − cos θ)) = (500, 500)
  r.mobility.driveArc(900, 500, 200);
  r.run(8000);
  CHECK_EQ(MoveStatus::Done, r.mobility.status());
  CHECK_NEAR(500.0, r.base.pose().x_mm, 6.0);
  CHECK_NEAR(500.0, r.base.pose().y_mm, 6.0);
  CHECK_NEAR(90.0, r.headingDeg(), 0.6);
}

TEST(mobility, open_loop_and_stop) {
  Rig r;
  r.mobility.driveOpenLoop(200, 0);
  r.run(1000);
  CHECK_EQ(MoveStatus::Running, r.mobility.status());
  CHECK_EQ(200, r.base.vMmS());

  r.mobility.stop();  // 按减速度减速停车
  CHECK(r.mobility.isIdle());
  r.run(1000);
  CHECK_EQ(0, r.base.vMmS());
  // 1 s 内从 0 加速到 200 mm/s，走了 100 mm；减速期间又走了 v² / (2a) = 67 mm
  CHECK_NEAR(167.0, r.base.pose().x_mm, 5.0);
}

TEST(mobility, halt_stops_output_immediately) {
  Rig r;
  r.mobility.driveOpenLoop(200, 0);
  r.run(1000);
  r.mobility.halt();
  CHECK_EQ(0, r.base.vMmS());
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
  CHECK(r.mobility.isIdle());
}

TEST(mobility, command_while_running_is_refused) {
  Rig r;
  CHECK_EQ(MoveStatus::Running, r.mobility.driveStraight(1000, 300));
  // 正在执行上一条指令：新指令不被接受，原来的指令继续执行
  CHECK_EQ(MoveStatus::Running, r.mobility.driveStraight(-1000, 300));
  r.run(6000);
  CHECK_NEAR(1000.0, r.base.pose().x_mm, 3.0);
}

TEST(mobility, invalid_command_fails_without_moving) {
  Rig r;
  CHECK_EQ(MoveStatus::Failed, r.mobility.driveStraight(0, 300));
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(MoveStatus::Failed, r.mobility.turnInPlace(900, 0));
}

TEST(mobility, speed_scale_limits_target) {
  Rig r;
  r.mobility.setSpeedScale(500);
  r.mobility.driveOpenLoop(200, 0);
  r.run(1000);
  CHECK_EQ(100, r.base.vMmS());
}

TEST(mobility, move_times_out_when_odometry_does_not_advance) {
  cfg::defaults();
  cfg::set(cfg::Id::move_timeout_margin_ms, 0);  // 超时 = 2 倍理论时间
  mock::setTimeUs(0);
  mock::Motor left, right;
  FrozenOdometry frozen;
  DriveBase base(left, right, &frozen);
  Mobility mobility(base);
  base.begin();
  // 指令车速 500 mm/s 被限制为最大车速 300 mm/s。
  // 理论时间 = 1000 mm / 300 mm/s + 1 s ≈ 4.3 s，超时是它的 2 倍 ≈ 8.7 s。
  CHECK_EQ(MoveStatus::Running, mobility.driveStraight(1000, 500));
  for (uint32_t t = 0; t < 8500; t += 20) {
    mock::advanceMs(20);
    mobility.update(mock::nowUs());
  }
  CHECK_EQ(MoveStatus::Running, mobility.status());
  for (uint32_t t = 0; t < 400; t += 20) {
    mock::advanceMs(20);
    mobility.update(mock::nowUs());
  }
  CHECK_EQ(MoveStatus::Failed, mobility.status());
  CHECK_EQ(0, left.power);  // 超时后停止输出
  CHECK_EQ(0, right.power);
}

// ---------------------------------------------------------------------------
// 里程计
// ---------------------------------------------------------------------------
TEST(odometry, time_odometry_integrates_commanded_speed) {
  mock::Motor left, right;
  TimeOdometry odom;
  DriveBase base(left, right, &odom);
  base.setWheelBaseMm(200);
  base.begin();
  const Pose origin = {0.0f, 0.0f, 0.0f};
  odom.reset(origin);
  base.update(mock::nowUs());

  // 以 200 mm/s² 加速到 100 mm/s（0.5 s，走 25 mm），再匀速 1 s（走 100 mm）
  base.setTarget(100, 0);
  for (uint32_t t = 0; t < 1500000UL; t += 20000) {
    mock::advanceMs(20);
    base.update(mock::nowUs());
  }
  CHECK_NEAR(125.0, odom.pose().x_mm, 1.0);
}

TEST(odometry, period_jitter_does_not_change_distance) {
  mock::Motor left, right;
  TimeOdometry odom;
  DriveBase base(left, right, &odom);
  base.setWheelBaseMm(200);
  base.begin();
  const Pose origin = {0.0f, 0.0f, 0.0f};
  odom.reset(origin);
  base.update(mock::nowUs());

  // 用不规则的周期运行同样的 1.5 s：7 ms、13 ms、5 ms、15 ms 交替
  base.setTarget(100, 0);
  static const uint32_t kSteps[4] = {7000, 13000, 5000, 15000};
  uint32_t total = 0;
  for (uint32_t i = 0; total < 1500000UL; ++i) {
    uint32_t dt = kSteps[i % 4];
    if (total + dt > 1500000UL) dt = 1500000UL - total;
    total += dt;
    mock::advanceUs(dt);
    base.update(mock::nowUs());
  }
  CHECK_NEAR(125.0, odom.pose().x_mm, 1.0);
}

TEST(odometry, encoder_odometry_from_ticks) {
  mock::Encoder left, right;
  EncoderOdometry odom;
  odom.setup(&left, &right, false, false);
  // 每个计数对应的距离：π × 65 / 1320 ≈ 0.1546 mm
  odom.setMmPerCount(kPi * 65.0f / 1320.0f);
  odom.setWheelBaseMm(200);
  const Pose origin = {0.0f, 0.0f, 0.0f};
  odom.reset(origin);
  odom.update(0, 0, 0);  // 第一个周期只建立基准

  // 两侧都前进 330 个计数（一圈的四分之一）
  left.ticks = 330;
  right.ticks = 330;
  odom.update(20000, 0, 0);
  const float quarter = kPi * 65.0f / 4.0f;  // ≈ 51.05 mm
  CHECK_NEAR(quarter, odom.pose().x_mm, 0.2);
  CHECK_NEAR(0.0, odom.pose().theta_rad, 1e-4);

  // 只有右轮前进 330 个计数：转过 quarter / 200 rad
  right.ticks = 660;
  odom.update(40000, 0, 0);
  CHECK_NEAR(quarter / 200.0f, odom.pose().theta_rad, 1e-3);
}

TEST(odometry, encoder_direction_invert) {
  mock::Encoder left, right;
  EncoderOdometry odom;
  odom.setup(&left, &right, true, true);  // 编码器的计数方向与前进方向相反
  odom.setMmPerCount(0.1f);
  odom.setWheelBaseMm(200);
  const Pose origin = {0.0f, 0.0f, 0.0f};
  odom.reset(origin);
  odom.update(0, 0, 0);
  left.ticks = -1000;  // 编码器倒着数，实际是前进
  right.ticks = -1000;
  odom.update(20000, 0, 0);
  CHECK_NEAR(100.0, odom.pose().x_mm, 0.01);
}
