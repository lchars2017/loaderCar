/**
 * @file src/control/mobility/mobility.cpp
 * @brief 移动控制实现：直线、转向、弧线和开环行驶的速度规划与完成判断。
 */
#include "control/mobility/mobility.h"

#include <math.h>

#include "config/config.h"

namespace {

const float kPi = 3.14159265f;

/**
 * @brief 整数开方。
 * @param[in] n 被开方数。
 * @return floor(sqrt(n))。
 */
uint32_t isqrt(uint32_t n) {
  uint32_t res = 0;
  uint32_t bit = 1UL << 30;
  while (bit > n) bit >>= 2;
  while (bit != 0) {
    if (n >= res + bit) {
      n -= res + bit;
      res = (res >> 1) + bit;
    } else {
      res >>= 1;
    }
    bit >>= 2;
  }
  return res;
}

/**
 * @brief 把角度折算到 (-π, π]。
 * @param[in] a 角度，单位 rad。
 * @return 折算后的角度，单位 rad。
 */
float wrapPi(float a) {
  a -= 2.0f * kPi * floorf((a + kPi) / (2.0f * kPi));
  return a;
}

/**
 * @brief 把角度换算成 0.1° 单位的绝对值。
 * @param[in] rad 角度，单位 rad。
 * @return 角度，单位 0.1°。
 */
uint32_t absDeg10(float rad) {
  if (rad < 0.0f) rad = -rad;
  return static_cast<uint32_t>(rad * (1800.0f / kPi));
}

/**
 * @brief 把角速度从 °/s 换算成 mrad/s。
 * @param[in] deg_s 角速度，单位 °/s。
 * @return 角速度，单位 mrad/s。
 */
int16_t degToMrad(float deg_s) {
  // 1 °/s = π / 180 rad/s = 1000 π / 180 mrad/s ≈ 17.45 mrad/s
  return static_cast<int16_t>(deg_s * (kPi * 1000.0f / 180.0f));
}

/**
 * @brief 把速度限制在 ±limit 之内。
 * @param[in] v 速度。
 * @param[in] limit 上限的绝对值。
 * @return 限制后的速度。
 */
int16_t clampSpeed(int32_t v, int32_t limit) {
  if (v > limit) return static_cast<int16_t>(limit);
  if (v < -limit) return static_cast<int16_t>(-limit);
  return static_cast<int16_t>(v);
}

}  // namespace

// ---------------------------------------------------------------------------
// 指令
// ---------------------------------------------------------------------------
void Mobility::start(Kind kind) {
  kind_ = kind;
  phase_ = Phase::Moving;
  status_ = MoveStatus::Running;
  last_pose_ = base_.pose();
  armed_ = true;  // 超时的起点在下一次 update() 时确定
}

void Mobility::fail() {
  base_.halt();
  kind_ = Kind::None;
  status_ = MoveStatus::Failed;
}

uint32_t Mobility::speedLimit(uint32_t cruise, int32_t remaining) {
  // v² = 2 × a × s，s 的单位是 mm
  // 曲线按 90% 的减速度计算，给底盘的减速度限制留出余量，
  // 这样实际速度能够跟上曲线，不会冲过停车点。
  uint32_t brake = isqrt(2UL * static_cast<uint32_t>(cfg::get(cfg::Id::decel_mm_s2)) * 9UL / 10UL *
                         static_cast<uint32_t>(remaining));
  return brake < cruise ? brake : cruise;
}

/**
 * @brief 估算理论行驶时间。
 * @param[in] path_mm 路程，单位 mm。
 * @param[in] speed_mm_s 车速，单位 mm/s。
 * @return 路程除以车速，再加上 1 s 的加减速余量，单位 ms。
 */
uint32_t nominalTimeMs(uint32_t path_mm, uint32_t speed_mm_s) {
  return path_mm * 1000UL / speed_mm_s + 1000UL;
}

MoveStatus Mobility::driveStraight(int32_t dist_mm, uint16_t speed_mm_s) {
  if (status_ == MoveStatus::Running) return MoveStatus::Running;
  if (dist_mm == 0 || speed_mm_s == 0) {
    status_ = MoveStatus::Failed;
    return status_;
  }
  int32_t max_speed = cfg::get(cfg::Id::max_speed_mm_s);
  speed_mm_s_ = static_cast<uint16_t>(clampSpeed(speed_mm_s, max_speed));
  target_mm_ = dist_mm > 0 ? dist_mm : -dist_mm;
  travelled_mm_ = 0.0f;
  dir_ = dist_mm > 0 ? 1 : -1;
  omega_mrad_s_ = 0;
  nominal_ms_ = nominalTimeMs(static_cast<uint32_t>(target_mm_), speed_mm_s_);
  start(Kind::Straight);
  return status_;
}

MoveStatus Mobility::turnInPlace(int16_t angle_deg10, uint16_t rate_deg_s) {
  if (status_ == MoveStatus::Running) return MoveStatus::Running;
  if (angle_deg10 == 0 || rate_deg_s == 0) {
    status_ = MoveStatus::Failed;
    return status_;
  }
  int32_t max_rate = cfg::get(cfg::Id::max_turn_rate_deg_s);
  rate_deg_s_ = rate_deg_s > max_rate ? static_cast<uint16_t>(max_rate) : rate_deg_s;
  target_theta_ = base_.pose().theta_rad + static_cast<float>(angle_deg10) * (kPi / 1800.0f);
  uint32_t sweep_deg10 = static_cast<uint32_t>(angle_deg10 > 0 ? angle_deg10 : -angle_deg10);
  // 时间 = 角度 ÷ 角速度：0.1° ÷ (°/s) 的单位是 0.1 s，所以乘 100 得到 ms
  nominal_ms_ = sweep_deg10 * 100UL / rate_deg_s_ + 1000UL;
  start(Kind::Turn);
  return status_;
}

MoveStatus Mobility::driveArc(int16_t angle_deg10, int32_t radius_mm, uint16_t speed_mm_s) {
  if (status_ == MoveStatus::Running) return MoveStatus::Running;
  if (angle_deg10 == 0 || radius_mm < 10 || speed_mm_s == 0) {
    status_ = MoveStatus::Failed;
    return status_;
  }
  int32_t max_speed = cfg::get(cfg::Id::max_speed_mm_s);
  speed_mm_s_ = static_cast<uint16_t>(clampSpeed(speed_mm_s, max_speed));
  // 弧长 = |角度| × 半径
  uint32_t sweep_deg10 = static_cast<uint32_t>(angle_deg10 > 0 ? angle_deg10 : -angle_deg10);
  target_mm_ = static_cast<int32_t>(static_cast<float>(sweep_deg10) * (kPi / 1800.0f) *
                                    static_cast<float>(radius_mm));
  travelled_mm_ = 0.0f;
  dir_ = 1;
  // ω = v / R：mm/s ÷ mm = rad/s，换算成 mrad/s
  omega_mrad_s_ = static_cast<int16_t>(
      static_cast<int32_t>(speed_mm_s_) * 1000 / radius_mm * (angle_deg10 > 0 ? 1 : -1));
  target_theta_ = base_.pose().theta_rad + static_cast<float>(angle_deg10) * (kPi / 1800.0f);
  nominal_ms_ = nominalTimeMs(static_cast<uint32_t>(target_mm_), speed_mm_s_);
  start(Kind::Arc);
  return status_;
}

void Mobility::driveOpenLoop(int16_t v_mm_s, int16_t omega_mrad_s) {
  int32_t max_speed = cfg::get(cfg::Id::max_speed_mm_s);
  int32_t max_rate_mrad = static_cast<int32_t>(cfg::get(cfg::Id::max_turn_rate_deg_s)) * 1754 / 100;
  base_.setTarget(clampSpeed(v_mm_s, max_speed), clampSpeed(omega_mrad_s, max_rate_mrad));
  kind_ = Kind::OpenLoop;
  status_ = MoveStatus::Running;
}

void Mobility::stop() {
  if (kind_ == Kind::None) return;
  kind_ = Kind::None;
  status_ = MoveStatus::Idle;
  base_.setTarget(0, 0);  // 底盘按减速度减速停车
}

void Mobility::halt() {
  base_.halt();
  kind_ = Kind::None;
  status_ = MoveStatus::Idle;
}

// ---------------------------------------------------------------------------
// 周期计算
// ---------------------------------------------------------------------------
bool Mobility::stepTurn(const Pose& pose, uint16_t rate_deg_s) {
  // 转向误差，折算到 (-π, π]
  float error = wrapPi(target_theta_ - pose.theta_rad);
  uint32_t error_deg10 = absDeg10(error);
  if (phase_ == Phase::Moving) {
    if (error_deg10 <= static_cast<uint32_t>(cfg::get(cfg::Id::turn_tol_deg10))) {
      phase_ = Phase::Stopping;
      base_.setTarget(0, 0);
    } else {
      // ω² = 2 × a × θ，θ 的单位是 0.1°
      // 与车速的曲线一样，按 90% 的减速度计算
      uint32_t brake = isqrt((2UL * static_cast<uint32_t>(cfg::get(cfg::Id::turn_decel_deg_s2)) * 9UL / 10UL *
                              error_deg10) / 10UL);
      uint32_t w = brake < rate_deg_s ? brake : rate_deg_s;
      base_.setTarget(0, degToMrad(error < 0.0f ? -static_cast<float>(w) : static_cast<float>(w)));
    }
    return false;
  }
  return base_.omegaMradS() == 0;
}

void Mobility::update(uint32_t now_us) {
  base_.update(now_us);
  if (kind_ == Kind::None) return;

  if (armed_) {
    // 指令发出后的第一个周期：确定超时时刻 = 起点 + 2 倍理论时间 + 余量
    armed_ = false;
    start_us_ = now_us;
    limit_us_ = now_us +
                (2UL * nominal_ms_ + static_cast<uint32_t>(cfg::get(cfg::Id::move_timeout_margin_ms))) *
                    1000UL;
  } else if (kind_ != Kind::OpenLoop && static_cast<int32_t>(now_us - limit_us_) >= 0) {
    fail();  // 超时没有完成
    return;
  }

  // 累计走过的路程
  const Pose pose = base_.pose();
  float dx = pose.x_mm - last_pose_.x_mm;
  float dy = pose.y_mm - last_pose_.y_mm;
  // 位移取绝对值：后退行驶时走过的路程同样增加
  travelled_mm_ += sqrtf(dx * dx + dy * dy);
  last_pose_ = pose;

  bool done = false;
  int32_t dist_tol = cfg::get(cfg::Id::dist_tol_mm);
  switch (kind_) {
    case Kind::Straight:
    case Kind::Arc: {
      int32_t remaining = target_mm_ - travelled_mm_;
      if (kind_ == Kind::Arc && remaining <= dist_tol) {
        // 弧线走完，剩下的朝向误差用原地转向补齐
        kind_ = Kind::ArcFixHeading;
        break;
      }
      if (remaining <= dist_tol) {
        phase_ = Phase::Stopping;
        base_.setTarget(0, 0);
        done = base_.vMmS() == 0;
      } else {
        uint32_t v = speedLimit(speed_mm_s_, remaining);
        if (kind_ == Kind::Arc) {
          // 保持 ω = v / R。角速度按底盘当前的实际车速换算，而不是按目标车速：
          // 起步和停车的加速过程中车速还在变化，这样弧线的半径才保持不变。
          int32_t actual_v = base_.vMmS();
          base_.setTarget(static_cast<int16_t>(v),
                          static_cast<int16_t>(omega_mrad_s_ * actual_v / static_cast<int32_t>(speed_mm_s_)));
        } else {
          base_.setTarget(static_cast<int16_t>(dir_ * static_cast<int32_t>(v)), 0);
        }
      }
      break;
    }
    case Kind::Turn:
      done = stepTurn(pose, rate_deg_s_);
      break;
    case Kind::ArcFixHeading:
      done = stepTurn(pose, static_cast<uint16_t>(cfg::get(cfg::Id::max_turn_rate_deg_s)));
      break;
    case Kind::OpenLoop:
      break;
    default:
      break;
  }

  if (done) {
    kind_ = Kind::None;
    status_ = MoveStatus::Done;
  }
}
