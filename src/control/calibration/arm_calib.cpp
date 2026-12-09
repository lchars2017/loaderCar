/**
 * @file src/control/calibration/arm_calib.cpp
 * @brief 工作臂关节拟合和平面正运动学的实现。
 */
#include "control/calibration/arm_calib.h"

#include <math.h>

namespace {

const float kDeg10ToRad = 0.00174532925f;  ///< 0.1° 换算成弧度

/**
 * @brief 四舍五入到 16 位整数。
 * @param[in] value 浮点值。
 * @return 最接近的整数。
 */
int16_t roundI16(float value) {
  return static_cast<int16_t>(value >= 0.0f ? value + 0.5f : value - 0.5f);
}

}  // namespace

bool solveArmJoint(const ArmJointPoint* marks, uint8_t count, ArmJointFit& out) {
  out = ArmJointFit{};
  if (marks == 0 || count < 2) return false;

  float sum_x = 0.0f;
  float sum_y = 0.0f;
  float sum_xx = 0.0f;
  float sum_xy = 0.0f;
  int16_t angle_min = 32767;
  int16_t angle_max = -32768;
  for (uint8_t i = 0; i < count; ++i) {
    float x = static_cast<float>(marks[i].pulse_us);
    float y = static_cast<float>(marks[i].angle_deg10);
    sum_x += x;
    sum_y += y;
    sum_xx += x * x;
    sum_xy += x * y;
    if (marks[i].angle_deg10 < angle_min) angle_min = marks[i].angle_deg10;
    if (marks[i].angle_deg10 > angle_max) angle_max = marks[i].angle_deg10;
  }
  if (angle_min == angle_max) return false;
  float denom = static_cast<float>(count) * sum_xx - sum_x * sum_x;
  if (fabsf(denom) < 1.0f) return false;
  float slope = (static_cast<float>(count) * sum_xy - sum_x * sum_y) / denom;
  if (fabsf(slope) < 1.0e-6f) return false;
  float intercept = (sum_y - slope * sum_x) / static_cast<float>(count);

  float us_min = (static_cast<float>(angle_min) - intercept) / slope;
  float us_max = (static_cast<float>(angle_max) - intercept) / slope;
  if (us_min < 500.0f || us_min > 2500.0f || us_max < 500.0f || us_max > 2500.0f) return false;
  int16_t pulse_min = roundI16(us_min);
  int16_t pulse_max = roundI16(us_max);
  if (pulse_min == pulse_max) return false;

  out.us_min = pulse_min;
  out.us_max = pulse_max;
  out.angle_min_deg10 = angle_min;
  out.angle_max_deg10 = angle_max;
  out.valid = true;
  return true;
}

ArmTip bucketTipForward(const int16_t joint_deg10[4], float boom_mm, float forearm_mm, float bucket_mm,
                        float pivot_x_mm, float pivot_z_mm) {
  float a0 = static_cast<float>(joint_deg10[0]) * kDeg10ToRad;
  float a1 = static_cast<float>(joint_deg10[1]) * kDeg10ToRad;
  float a2 = static_cast<float>(joint_deg10[2]) * kDeg10ToRad;

  float elbow_x = pivot_x_mm + boom_mm * cosf(a0);
  float elbow_z = pivot_z_mm + boom_mm * sinf(a0);
  float wrist_x = elbow_x + forearm_mm * cosf(a0 + a1);
  float wrist_z = elbow_z + forearm_mm * sinf(a0 + a1);
  ArmTip tip;
  tip.x_mm = wrist_x + bucket_mm * cosf(a0 + a1 + a2);
  tip.z_mm = wrist_z + bucket_mm * sinf(a0 + a1 + a2);
  return tip;
}