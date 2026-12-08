/**
 * @file src/control/bucket/bucket_controller.cpp
 * @brief 工作臂控制实现：余弦缓动插补、限位检查和角度到脉宽的换算。
 */
#include "control/bucket/bucket_controller.h"

#include <string.h>

#include "config/config.h"

namespace {

// 平滑曲线（余弦缓动）的整数查表，取值 0～255。
// 它的峰值速度是平均速度的 π/2 倍，下面的运动时间按这个比例放宽，
// 这样每个关节都不会超过限速。
const uint8_t kEase[33] = {
    0,   1,   2,   5,   10,  15,  21,  29,  37,  47,  57,
    67,  79,  90,  103, 115, 127, 140, 152, 165, 176, 188,
    198, 208, 218, 226, 234, 240, 245, 250, 253, 254, 255};
const uint32_t kEasePeakPercent = 157;  // π/2 ≈ 1.57

enum JointParam : uint8_t { kMin = 0, kMax, kRate, kDelay };

// 关节参数在配置表中的位置
const cfg::Id kJointParam[4][4] = {
    {cfg::Id::joint0_min_deg10, cfg::Id::joint0_max_deg10, cfg::Id::joint0_max_rate_deg_s, cfg::Id::joint0_start_delay_ms},
    {cfg::Id::joint1_min_deg10, cfg::Id::joint1_max_deg10, cfg::Id::joint1_max_rate_deg_s, cfg::Id::joint1_start_delay_ms},
    {cfg::Id::joint2_min_deg10, cfg::Id::joint2_max_deg10, cfg::Id::joint2_max_rate_deg_s, cfg::Id::joint2_start_delay_ms},
    {cfg::Id::joint3_min_deg10, cfg::Id::joint3_max_deg10, cfg::Id::joint3_max_rate_deg_s, cfg::Id::joint3_start_delay_ms},
};

// 预设姿态在配置表中的位置：[姿态][关节]
const cfg::Id kPoseParam[static_cast<uint8_t>(PoseId::Count)][4] = {
    {cfg::Id::pose0_j0_deg10, cfg::Id::pose0_j1_deg10, cfg::Id::pose0_j2_deg10, cfg::Id::pose0_j3_deg10},
    {cfg::Id::pose1_j0_deg10, cfg::Id::pose1_j1_deg10, cfg::Id::pose1_j2_deg10, cfg::Id::pose1_j3_deg10},
    {cfg::Id::pose2_j0_deg10, cfg::Id::pose2_j1_deg10, cfg::Id::pose2_j2_deg10, cfg::Id::pose2_j3_deg10},
    {cfg::Id::pose3_j0_deg10, cfg::Id::pose3_j1_deg10, cfg::Id::pose3_j2_deg10, cfg::Id::pose3_j3_deg10},
    {cfg::Id::pose4_j0_deg10, cfg::Id::pose4_j1_deg10, cfg::Id::pose4_j2_deg10, cfg::Id::pose4_j3_deg10},
    {cfg::Id::pose5_j0_deg10, cfg::Id::pose5_j1_deg10, cfg::Id::pose5_j2_deg10, cfg::Id::pose5_j3_deg10},
    {cfg::Id::pose6_j0_deg10, cfg::Id::pose6_j1_deg10, cfg::Id::pose6_j2_deg10, cfg::Id::pose6_j3_deg10},
};

// 各关节最小角度、最大角度对应的脉宽（µs）。安装方向相反的舵机把两个数值对调。
const uint16_t kUsAtMin[4] = {SERVO_PULSE_MIN_US_0, SERVO_PULSE_MIN_US_1, SERVO_PULSE_MIN_US_2, SERVO_PULSE_MIN_US_3};
const uint16_t kUsAtMax[4] = {SERVO_PULSE_MAX_US_0, SERVO_PULSE_MAX_US_1, SERVO_PULSE_MAX_US_2, SERVO_PULSE_MAX_US_3};

/**
 * @brief 计算余弦缓动曲线在某一时刻的值。
 * @param[in] t 从动作开始经过的时间，单位 ms。
 * @param[in] duration 动作的总时间，单位 ms。
 * @return 缓动值，范围 0～255。
 */
uint32_t easeValue(uint32_t t, uint32_t duration) {
  // 把 0～duration 分成 32 段，段内线性插值
  uint32_t pos = t * 32 / duration;
  if (pos >= 32) return 255;
  uint32_t frac = (t * 32 - pos * duration) * 255 / duration;
  return (static_cast<uint32_t>(kEase[pos]) * (255 - frac) + static_cast<uint32_t>(kEase[pos + 1]) * frac) / 255;
}

}  // namespace

int16_t BucketController::clampAngle(uint8_t joint, int16_t angle_deg10) {
  if (joint >= 4) return angle_deg10;
  int32_t lo = cfg::get(kJointParam[joint][kMin]);
  int32_t hi = cfg::get(kJointParam[joint][kMax]);
  if (lo > hi) {
    int32_t t = lo;
    lo = hi;
    hi = t;
  }
  if (angle_deg10 < lo) return static_cast<int16_t>(lo);
  if (angle_deg10 > hi) return static_cast<int16_t>(hi);
  return angle_deg10;
}

uint16_t bucketAngleToUs(uint8_t joint, int16_t angle_deg10) {
  int32_t lo = cfg::get(kJointParam[joint][kMin]);
  int32_t hi = cfg::get(kJointParam[joint][kMax]);
  angle_deg10 = BucketController::clampAngle(joint, angle_deg10);
  if (hi == lo) return kUsAtMin[joint];
  // 每个关节标定两个端点（最小角度、最大角度对应的脉宽），中间按线性插值
  int32_t us = static_cast<int32_t>(kUsAtMin[joint]) +
               static_cast<int32_t>(angle_deg10 - lo) * (static_cast<int32_t>(kUsAtMax[joint]) - static_cast<int32_t>(kUsAtMin[joint])) /
                   (hi - lo);
  if (us < 500) us = 500;
  if (us > 2500) us = 2500;
  return static_cast<uint16_t>(us);
}

void BucketController::poseAngles(PoseId pose, BucketPose& out) {
  if (static_cast<uint8_t>(pose) >= static_cast<uint8_t>(PoseId::Count)) pose = PoseId::Travel;
  for (uint8_t j = 0; j < 4; ++j) {
    out[j] = clampAngle(j, cfg::getI16(kPoseParam[static_cast<uint8_t>(pose)][j]));
  }
}

BucketController::BucketController(hal::PwmServo* const servos[4]) {
  for (uint8_t j = 0; j < 4; ++j) servos_[j] = servos[j];
}

void BucketController::begin() {
  poseAngles(PoseId::Travel, current_);
  memcpy(start_, current_, sizeof(start_));
  memcpy(target_, current_, sizeof(target_));
  for (uint8_t j = 0; j < 4; ++j) {
    if (servos_[j] != 0) servos_[j]->begin(bucketAngleToUs(j, current_[j]));
  }
  status_ = BucketStatus::Idle;
  armed_ = false;
}

bool BucketController::start(const BucketPose& target, uint16_t time_limit_ms) {
  if (status_ == BucketStatus::Moving) return false;
  for (uint8_t j = 0; j < 4; ++j) {
    target_[j] = clampAngle(j, target[j]);
    start_[j] = current_[j];
  }
  if (time_limit_ms == 0) time_limit_ms = static_cast<uint16_t>(cfg::get(cfg::Id::bucket_move_timeout_ms));
  limit_ms_ = time_limit_ms;
  armed_ = true;  // 运动时间在下一次 update() 时根据当前角度计算
  status_ = BucketStatus::Moving;
  return true;
}

bool BucketController::moveTo(PoseId target, uint16_t time_limit_ms) {
  BucketPose angles;
  poseAngles(target, angles);
  return start(angles, time_limit_ms);
}

bool BucketController::moveToCustom(const BucketPose& target, uint16_t time_limit_ms) {
  return start(target, time_limit_ms);
}

void BucketController::hold() {
  // 不再改变角度，舵机保持最后的脉宽
  status_ = BucketStatus::Idle;
  armed_ = false;
}

void BucketController::joints(BucketPose& out) const {
  memcpy(out, current_, sizeof(current_));
}

bool BucketController::atPose(PoseId pose, int16_t tol_deg10) const {
  BucketPose want;
  poseAngles(pose, want);
  for (uint8_t j = 0; j < 4; ++j) {
    int16_t d = static_cast<int16_t>(current_[j] - want[j]);
    if (d > tol_deg10 || d < -tol_deg10) return false;
  }
  return true;
}

void BucketController::update(uint32_t now_ms) {
  if (status_ != BucketStatus::Moving) return;

  if (armed_) {
    // 运动时间：取各关节中「启动延时 + 角度变化量 ÷ 速度上限」的最大值，
    // 再按平滑曲线的峰值速度放宽。四个关节同时结束。
    armed_ = false;
    start_ms_ = now_ms;
    uint32_t finish = 0;
    for (uint8_t j = 0; j < 4; ++j) {
      int32_t delta = static_cast<int32_t>(target_[j]) - static_cast<int32_t>(start_[j]);
      if (delta == 0) continue;  // 这个关节不需要运动：它的启动延时不计入动作时间
      if (delta < 0) delta = -delta;
      int32_t rate = cfg::get(kJointParam[j][kRate]);  // °/s
      if (rate < 1) rate = 1;
      // 角度是 0.1°：(0.1°) ÷ (°/s) = 0.1 s，乘 100 得到 ms
      uint32_t move_ms = static_cast<uint32_t>(delta) * 100UL * kEasePeakPercent / 100UL / static_cast<uint32_t>(rate);
      uint32_t f = static_cast<uint32_t>(cfg::get(kJointParam[j][kDelay])) + move_ms;
      if (f > finish) finish = f;
    }
    duration_ms_ = finish;
  }

  // 时间差用无符号数相减计算
  uint32_t t = now_ms - start_ms_;
  if (t > limit_ms_) {
    // 超时：保持当前角度
    status_ = BucketStatus::Failed;
    return;
  }

  if (duration_ms_ == 0 || t >= duration_ms_) {
    for (uint8_t j = 0; j < 4; ++j) current_[j] = target_[j];
  } else {
    for (uint8_t j = 0; j < 4; ++j) {
      uint32_t delay = static_cast<uint32_t>(cfg::get(kJointParam[j][kDelay]));
      int32_t angle = start_[j];
      if (t > delay) {
        // 关节的运动区间是 [delay, duration_ms_]
        uint32_t span = duration_ms_ - delay;
        uint32_t s = easeValue(t - delay, span);
        int32_t delta = static_cast<int32_t>(target_[j]) - static_cast<int32_t>(start_[j]);
        angle += static_cast<int32_t>(delta * static_cast<int32_t>(s) / 255);
      }
      current_[j] = static_cast<int16_t>(angle);
    }
  }

  for (uint8_t j = 0; j < 4; ++j) {
    if (servos_[j] != 0) servos_[j]->writeUs(bucketAngleToUs(j, current_[j]));
  }

  if (duration_ms_ == 0 || t >= duration_ms_) status_ = BucketStatus::Done;
}
