/**
 * @file src/control/perception/perception.cpp
 * @brief 感知算法实现：地标检测、位姿修正和距离对位。
 */
#include "control/perception/perception.h"

#include <math.h>

#include "config/config.h"

namespace {

// 判定「顶住障碍」需要的最小前进车速（mm/s）
const int16_t kStuckMinSpeed = 10;

// 距离不再减小的容差（mm）。一个采样周期内距离的减小量小于这个值，就算没有减小。
const int16_t kStuckEps = 1;

/**
 * @brief 判断车速是否足够大，可以认为小车在运动。
 * @param[in] v_mm_s 车速，单位 mm/s。
 * @return |v| > kStuckMinSpeed 时返回 true。
 */
bool moving(int16_t v_mm_s) { return v_mm_s > kStuckMinSpeed || v_mm_s < -kStuckMinSpeed; }

}  // namespace

// ---------------------------------------------------------------------------
// LandmarkDetector
// ---------------------------------------------------------------------------
void LandmarkDetector::reset() {
  have_prev_ = false;
  stuck_count_ = 0;
  wall_armed_ = true;
}

Landmark LandmarkDetector::update(const RangeReading& raw, const RangeReading& filtered, int16_t v_mm_s) {
  Landmark event = Landmark::None;

  // ---- 到达墙面：用低通滤波后的距离，加回差 ----
  if (filtered.quality == RangeQuality::Good && wall_target_mm_ > 0) {
    uint16_t d = filtered.mm;
    if (wall_armed_) {
      if (d <= wall_target_mm_) {
        wall_armed_ = false;
        event = Landmark::ReachWall;
      }
    } else {
      uint16_t rearm = static_cast<uint16_t>(wall_target_mm_ + cfg::get(cfg::Id::wall_hysteresis_mm));
      if (d >= rearm) wall_armed_ = true;
    }
  }

  // ---- 顶住障碍：收到前进指令，但距离不再减小 ----
  const bool forward = v_mm_s > kStuckMinSpeed;
  if (forward && filtered.quality == RangeQuality::Good) {
    // 刚开始前进时，滤波后的距离要过几个样本才开始变化（中值窗口和低通滤波都有滞后）。
    // 这段时间作为预热期，不参与顶住判断，避免刚起步时被误判为顶住。
    if (!forward_prev_) {
      stuck_count_ = 0;
      warmup_left_ = static_cast<uint8_t>(cfg::get(cfg::Id::range_median_n));
      baseline_ready_ = false;
    } else if (filtered.t_ms != last_filt_ms_) {
      if (warmup_left_ > 0) {
        --warmup_left_;
      } else if (!baseline_ready_ || filtered.mm + kStuckEps < prev_filt_mm_) {
        stuck_count_ = 0;  // 距离还在减小，没有顶住
      } else if (stuck_count_ < 255) {
        ++stuck_count_;
      }
      prev_filt_mm_ = filtered.mm;
      baseline_ready_ = true;
    }
    last_filt_ms_ = filtered.t_ms;
  } else {
    // 没有在前进，或者距离无效：重新开始计数，下次前进时重新预热
    stuck_count_ = 0;
    baseline_ready_ = false;
  }
  forward_prev_ = forward;
  if (stuck_count_ >= cfg::get(cfg::Id::stuck_samples)) {
    return Landmark::Stuck;  // 顶住障碍优先于其他事件
  }

  // ---- 距离跳变：用中值滤波后的距离 ----
  // 小车匀速接近平面时，距离每个采样周期只变化「速度 × 周期」。
  if (raw.quality != RangeQuality::Good) {
    have_prev_ = false;  // 样本无效，重新建立基准
  } else if (raw.t_ms != last_raw_ms_) {
    if (have_prev_) {
      uint16_t speed = static_cast<uint16_t>(moving(v_mm_s) ? (v_mm_s > 0 ? v_mm_s : -v_mm_s) : 0);
      uint32_t expected = static_cast<uint32_t>(speed) * static_cast<uint32_t>(cfg::get(cfg::Id::range_period_ms)) / 1000UL;
      uint32_t threshold = static_cast<uint32_t>(cfg::get(cfg::Id::jump_threshold_mm)) + expected;
      int32_t change = static_cast<int32_t>(raw.mm) - static_cast<int32_t>(prev_mm_);
      // 同一个样本既到达墙面又表现为距离跳变时，以「到达墙面」为准
      if (event == Landmark::None) {
        if (change < 0 && static_cast<uint32_t>(-change) > threshold) {
          event = Landmark::JumpNear;
        } else if (change > 0 && static_cast<uint32_t>(change) > threshold) {
          event = Landmark::JumpFar;
        }
      }
    }
    prev_mm_ = raw.mm;
    last_raw_ms_ = raw.t_ms;
    have_prev_ = true;
  }

  return event;
}

// ---------------------------------------------------------------------------
// PoseEstimator
// ---------------------------------------------------------------------------
void PoseEstimator::reset(const Pose& p) {
  pose_ = p;
  offset_x_mm_ = 0.0f;
  offset_y_mm_ = 0.0f;
}

void PoseEstimator::update(const Pose& odometry) {
  pose_.x_mm = odometry.x_mm + offset_x_mm_;
  pose_.y_mm = odometry.y_mm + offset_y_mm_;
  pose_.theta_rad = odometry.theta_rad;
}

void PoseEstimator::correctAlongHeading(int32_t reference_mm, uint16_t range_mm) {
  float c = cosf(pose_.theta_rad);
  float s = sinf(pose_.theta_rad);
  // 当前位置沿车头方向的投影
  float along = pose_.x_mm * c + pose_.y_mm * s;
  float delta = static_cast<float>(reference_mm) - static_cast<float>(range_mm) - along;
  offset_x_mm_ += delta * c;
  offset_y_mm_ += delta * s;
  pose_.x_mm += delta * c;
  pose_.y_mm += delta * s;
}

// ---------------------------------------------------------------------------
// ApproachController
// ---------------------------------------------------------------------------
int16_t ApproachController::update(uint16_t range_mm, bool range_valid) {
  int32_t error = static_cast<int32_t>(range_mm) - static_cast<int32_t>(target_mm_);
  int32_t deadband = cfg::get(cfg::Id::approach_deadband_mm);
  if (!range_valid || (error <= deadband && error >= -deadband)) {
    settled_ = true;
    return 0;
  }
  settled_ = false;

  // 比例控制，kp 的单位是 (mm/s)/mm × 1000
  int32_t v = static_cast<int32_t>(cfg::get(cfg::Id::approach_kp_milli)) * error / 1000;
  int32_t vmin = cfg::get(cfg::Id::approach_vmin_mm_s);
  int32_t vmax = cfg::get(cfg::Id::approach_vmax_mm_s);
  if (vmax < vmin) vmax = vmin;
  if (v > vmax) v = vmax;
  if (v < -vmax) v = -vmax;
  if (v > 0 && v < vmin) v = vmin;
  if (v < 0 && v > -vmin) v = -vmin;
  return static_cast<int16_t>(v);
}

// ---------------------------------------------------------------------------
// StereoAlignController
// ---------------------------------------------------------------------------
void StereoAlignController::update(bool angle_valid, uint16_t distance_mm, bool distance_valid,
                                   int16_t angle_deg10, int16_t& v_mm_s, int16_t& omega_mrad_s) {
  v_mm_s = approach_.update(distance_mm, distance_valid);

  int32_t deadband = cfg::get(cfg::Id::align_angle_deadband_deg10);
  // 距离已经到位时不再修正角度，避免在参考面附近来回摆动
  angle_settled_ = angle_valid && angle_deg10 <= deadband && angle_deg10 >= -deadband;
  if (!angle_valid || angle_settled_ || !distance_valid) {
    omega_mrad_s = 0;
    return;
  }
  // ω = kθ × θ：kθ 的单位是 1/s，角度是 0.1°，换算成 mrad/s 要乘 π / 1800。
  // 相对角为正（右路比左路远）表示车头顺时针偏转了，要逆时针转回去，所以符号不变。
  int32_t omega = static_cast<int32_t>(cfg::get(cfg::Id::align_angle_kp_1_s)) * angle_deg10 * 1745 / 1000;
  const int16_t kOmegaLimit = 500;  // 对位时的角速度不超过 500 mrad/s
  if (omega > kOmegaLimit) omega = kOmegaLimit;
  if (omega < -kOmegaLimit) omega = -kOmegaLimit;
  omega_mrad_s = static_cast<int16_t>(omega);
}

bool StereoAlignController::settled(bool require_angle) const {
  if (!approach_.settled()) return false;
  return !require_angle || angle_settled_;
}
