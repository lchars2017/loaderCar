/**
 * @file src/app/calibration/calibration_manager.cpp
 * @brief 半自动标定会话的实现：采样、中值/均值、拟合和写回标定块。
 */
#include "app/calibration/calibration_manager.h"

#include <math.h>

#include "config/calib.h"
#include "robot_params.h"

namespace {

const uint32_t kSampleWindowMs = 2000;  ///< 每个采样点的采集时长
const uint32_t kRangeSamplePeriodMs = 60;  ///< 超声采样的最小间隔
const uint8_t kMinRangeSamples = 3;     ///< 每个点每路至少需要的样本数
const uint8_t kRangeTargetPoints = 6;   ///< 进度显示用：计划采集的点数

/** @brief 每个关节的 4 个标定项在 cal 表中的编号。 */
const cal::Id kArmUsMin[4] = {cal::Id::arm_j0_us_min, cal::Id::arm_j1_us_min, cal::Id::arm_j2_us_min,
                              cal::Id::arm_j3_us_min};
const cal::Id kArmUsMax[4] = {cal::Id::arm_j0_us_max, cal::Id::arm_j1_us_max, cal::Id::arm_j2_us_max,
                              cal::Id::arm_j3_us_max};
const cal::Id kArmAngleMin[4] = {cal::Id::arm_j0_angle_min_deg10, cal::Id::arm_j1_angle_min_deg10,
                                 cal::Id::arm_j2_angle_min_deg10, cal::Id::arm_j3_angle_min_deg10};
const cal::Id kArmAngleMax[4] = {cal::Id::arm_j0_angle_max_deg10, cal::Id::arm_j1_angle_max_deg10,
                                 cal::Id::arm_j2_angle_max_deg10, cal::Id::arm_j3_angle_max_deg10};

/** @brief 每个预设姿态的 4 个关节角度在 cal 表中的编号。 */
const cal::Id kPoseCal[static_cast<uint8_t>(PoseId::Count)][4] = {
    {cal::Id::pose0_j0_deg10, cal::Id::pose0_j1_deg10, cal::Id::pose0_j2_deg10, cal::Id::pose0_j3_deg10},
    {cal::Id::pose1_j0_deg10, cal::Id::pose1_j1_deg10, cal::Id::pose1_j2_deg10, cal::Id::pose1_j3_deg10},
    {cal::Id::pose2_j0_deg10, cal::Id::pose2_j1_deg10, cal::Id::pose2_j2_deg10, cal::Id::pose2_j3_deg10},
    {cal::Id::pose3_j0_deg10, cal::Id::pose3_j1_deg10, cal::Id::pose3_j2_deg10, cal::Id::pose3_j3_deg10},
    {cal::Id::pose4_j0_deg10, cal::Id::pose4_j1_deg10, cal::Id::pose4_j2_deg10, cal::Id::pose4_j3_deg10},
    {cal::Id::pose5_j0_deg10, cal::Id::pose5_j1_deg10, cal::Id::pose5_j2_deg10, cal::Id::pose5_j3_deg10},
    {cal::Id::pose6_j0_deg10, cal::Id::pose6_j1_deg10, cal::Id::pose6_j2_deg10, cal::Id::pose6_j3_deg10},
};

/**
 * @brief 四舍五入到整数。
 * @param[in] value 浮点值。
 * @return 最接近的整数。
 */
int32_t roundInt(float value) { return static_cast<int32_t>(value >= 0.0f ? value + 0.5f : value - 0.5f); }

}  // namespace

void CalibrationManager::begin(uint32_t now_ms) {
  now_ms_ = now_ms;
  session_ = CalSession::None;
  sampling_ = false;
  point_count_ = 0;
  imu_count_ = 0;
  for (uint8_t j = 0; j < 4; ++j) arm_mark_count_[j] = 0;
  for (uint8_t p = 0; p < static_cast<uint8_t>(PoseId::Count); ++p) pose_mark_mask_[p] = 0;
}

bool CalibrationManager::armMark(uint8_t joint, int16_t angle_deg10) {
  if (joint >= 4 || arm_mark_count_[joint] >= kMaxArmMarks) return false;
  uint16_t pulse = bucket_.currentPulse(joint);
  if (pulse < 500 || pulse > 2500) return false;
  ArmJointPoint& p = arm_marks_[joint][arm_mark_count_[joint]++];
  p.pulse_us = static_cast<int16_t>(pulse);
  p.angle_deg10 = angle_deg10;
  return true;
}

bool CalibrationManager::armSolve(uint8_t joint) {
  if (joint >= 4) return false;
  ArmJointFit fit;
  if (!solveArmJoint(arm_marks_[joint], arm_mark_count_[joint], fit)) return false;
  bool ok = cal::set(kArmUsMin[joint], fit.us_min) && cal::set(kArmUsMax[joint], fit.us_max) &&
            cal::set(kArmAngleMin[joint], fit.angle_min_deg10) &&
            cal::set(kArmAngleMax[joint], fit.angle_max_deg10);
  if (ok) arm_mark_count_[joint] = 0;
  return ok;
}

bool CalibrationManager::poseMark(PoseId pose, uint8_t joint) {
  uint8_t p = static_cast<uint8_t>(pose);
  if (p >= static_cast<uint8_t>(PoseId::Count) || joint >= 4) return false;
  BucketPose angles;
  bucket_.joints(angles);
  pose_mark_[p][joint] = angles[joint];
  pose_mark_mask_[p] = static_cast<uint8_t>(pose_mark_mask_[p] | (1u << joint));
  return true;
}

bool CalibrationManager::poseSave(PoseId pose) {
  uint8_t p = static_cast<uint8_t>(pose);
  if (p >= static_cast<uint8_t>(PoseId::Count) || pose_mark_mask_[p] != 0x0F) return false;
  bool ok = true;
  for (uint8_t j = 0; j < 4; ++j) ok = cal::set(kPoseCal[p][j], pose_mark_[p][j]) && ok;
  return ok;
}

bool CalibrationManager::armGround() {
  BucketPose angles;
  bucket_.joints(angles);
  uint8_t p = static_cast<uint8_t>(PoseId::ScoopDown);
  bool ok = true;
  for (uint8_t j = 0; j < 4; ++j) {
    pose_mark_[p][j] = angles[j];
    ok = cal::set(kPoseCal[p][j], angles[j]) && ok;
  }
  pose_mark_mask_[p] = 0x0F;
  return ok;
}

bool CalibrationManager::scoopSet(int16_t mm) { return cal::set(cal::Id::arm_scoop_forward_mm, mm); }

void CalibrationManager::update(uint32_t now_ms) {
  now_ms_ = now_ms;
  if (!sampling_) return;

  if (session_ == CalSession::Range) {
    if (now_ms - last_sample_ms_ >= kRangeSamplePeriodMs) {
      last_sample_ms_ = now_ms;
      RangeReading left = stereo_.leftRaw();
      RangeReading right = stereo_.rightRaw();
      if (left.quality == RangeQuality::Good && left.t_ms != last_left_t_ms_ &&
          left_count_ < kMaxRangeSamples) {
        left_samples_[left_count_++] = left.mm;
        last_left_t_ms_ = left.t_ms;
      }
      if (right.quality == RangeQuality::Good && right.t_ms != last_right_t_ms_ &&
          right_count_ < kMaxRangeSamples) {
        right_samples_[right_count_++] = right.mm;
        last_right_t_ms_ = right.t_ms;
      }
    }
    if (now_ms >= sample_until_ms_) finishRangePoint();
  } else if (session_ == CalSession::Imu) {
    if (attitude_.hasSample() && now_ms - last_imu_sample_ms_ >= 60) {
      hal::ImuSample s = attitude_.lastRawSample();
      if (s.t_us != last_imu_t_us_ && imu_count_ < kMaxImuSamples) {
        last_imu_t_us_ = s.t_us;
        last_imu_sample_ms_ = now_ms;
        ImuLevelSample& dst = imu_samples_[imu_count_++];
        for (uint8_t axis = 0; axis < 3; ++axis) dst.accel_mg[axis] = s.accel_mg[axis];
        int16_t gyro = s.gyro_mrad_s[robot::ImuMount::kYawAxis < 3 ? robot::ImuMount::kYawAxis : 2];
        dst.gyro_mrad_s_z = static_cast<int16_t>(gyro * robot::ImuMount::kYawSign);
      }
    }
    if (now_ms >= sample_until_ms_) finishImuLevel();
  }
}

bool CalibrationManager::rangeStart() {
  if (active()) return false;
  point_count_ = 0;
  session_ = CalSession::Range;
  sampling_ = false;
  return true;
}

bool CalibrationManager::rangePoint(int16_t tape_mm, int16_t angle_deg10) {
  if (session_ != CalSession::Range || sampling_) return false;
  if (tape_mm <= 0) return false;
  pending_tape_mm_ = tape_mm;
  pending_angle_deg10_ = angle_deg10;
  left_count_ = 0;
  right_count_ = 0;
  last_left_t_ms_ = 0;
  last_right_t_ms_ = 0;
  last_sample_ms_ = now_ms_ - kRangeSamplePeriodMs;
  sample_until_ms_ = now_ms_ + kSampleWindowMs;
  sampling_ = true;
  return true;
}

void CalibrationManager::finishRangePoint() {
  if (left_count_ >= kMinRangeSamples && right_count_ >= kMinRangeSamples &&
      point_count_ < kMaxRangePoints) {
    RangeCalPoint& p = points_[point_count_++];
    p.tape_mm = pending_tape_mm_;
    p.angle_deg10 = pending_angle_deg10_;
    p.left_mm = static_cast<int16_t>(median(left_samples_, left_count_));
    p.right_mm = static_cast<int16_t>(median(right_samples_, right_count_));
  }
  left_count_ = 0;
  right_count_ = 0;
  sampling_ = false;
}

bool CalibrationManager::rangeSolve() {
  if (session_ != CalSession::Range || point_count_ < 3) return false;
  RangeCalFit fit;
  if (!solveRangeCalibration(points_, point_count_, fit)) return false;
  bool ok = cal::set(cal::Id::range_l_fwd_mm, roundInt(fit.fwd_l_mm)) &&
            cal::set(cal::Id::range_r_fwd_mm, roundInt(fit.fwd_r_mm)) &&
            cal::set(cal::Id::range_l_scale_pm, roundInt(fit.scale_l_pm)) &&
            cal::set(cal::Id::range_r_scale_pm, roundInt(fit.scale_r_pm));
  if (fit.lateral_valid) {
    ok = ok && cal::set(cal::Id::range_l_lat_mm, roundInt(fit.lat_l_mm)) &&
         cal::set(cal::Id::range_r_lat_mm, roundInt(fit.lat_r_mm)) &&
         cal::set(cal::Id::range_l_yaw_deg10, roundInt(fit.yaw_l_deg10)) &&
         cal::set(cal::Id::range_r_yaw_deg10, roundInt(fit.yaw_r_deg10));
  } else {
    cal::setValid(cal::Category::RangeLateralYaw, false);
  }
  session_ = CalSession::None;
  sampling_ = false;
  return ok;
}

bool CalibrationManager::imuLevel() {
  if (active()) return false;
  imu_count_ = 0;
  last_imu_t_us_ = 0;
  last_imu_sample_ms_ = now_ms_ - 60;
  session_ = CalSession::Imu;
  sample_until_ms_ = now_ms_ + kSampleWindowMs;
  sampling_ = true;
  return true;
}

void CalibrationManager::finishImuLevel() {
  ImuLevelFit fit;
  if (solveImuLevel(imu_samples_, imu_count_, fit) && fit.valid) {
    cal::set(cal::Id::imu_pitch_zero_deg10, roundInt(fit.pitch_zero_deg10));
    cal::set(cal::Id::imu_roll_zero_deg10, roundInt(fit.roll_zero_deg10));
    cal::set(cal::Id::imu_gyro_bias_mrad_s, roundInt(fit.gyro_bias_mrad_s));
  }
  session_ = CalSession::None;
  sampling_ = false;
}

void CalibrationManager::abort() {
  session_ = CalSession::None;
  sampling_ = false;
  left_count_ = 0;
  right_count_ = 0;
  imu_count_ = 0;
  // 中止也清空未完成的关节标记和姿态标记，方便重新开始
  for (uint8_t j = 0; j < 4; ++j) arm_mark_count_[j] = 0;
  for (uint8_t p = 0; p < static_cast<uint8_t>(PoseId::Count); ++p) pose_mark_mask_[p] = 0;
}

uint8_t CalibrationManager::progress() const {
  if (session_ == CalSession::Range) {
    uint32_t p = static_cast<uint32_t>(point_count_) * 100u / kRangeTargetPoints;
    return static_cast<uint8_t>(p > 100u ? 100u : p);
  }
  if (session_ == CalSession::Imu) {
    uint32_t p = static_cast<uint32_t>(imu_count_) * 100u / kMaxImuSamples;
    return static_cast<uint8_t>(p > 100u ? 100u : p);
  }
  return 0;
}

uint16_t CalibrationManager::median(uint16_t* values, uint8_t count) {
  if (count == 0) return 0;
  // 样本数最多 32 个，插入排序足够
  for (uint8_t i = 1; i < count; ++i) {
    uint16_t v = values[i];
    int16_t j = static_cast<int16_t>(i) - 1;
    while (j >= 0 && values[j] > v) {
      values[j + 1] = values[j];
      --j;
    }
    values[j + 1] = v;
  }
  return values[count / 2];
}