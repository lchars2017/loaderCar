/**
 * @file src/control/calibration/imu_calib.cpp
 * @brief MPU6050 水平零位和陀螺比例因子的反演。
 */
#include "control/calibration/imu_calib.h"

#include <math.h>

namespace {

const float kRadToDeg10 = 572.9578f;  ///< 1 rad 换算成 0.1°
const float kPi = 3.14159265f;

}  // namespace

bool solveImuLevel(const ImuLevelSample* samples, uint8_t count, ImuLevelFit& out) {
  out = ImuLevelFit{};
  if (samples == 0 || count < 10) return false;

  float sum[3] = {0.0f, 0.0f, 0.0f};
  float sum_gyro = 0.0f;
  for (uint8_t i = 0; i < count; ++i) {
    for (uint8_t axis = 0; axis < 3; ++axis) sum[axis] += static_cast<float>(samples[i].accel_mg[axis]);
    sum_gyro += static_cast<float>(samples[i].gyro_mrad_s_z);
  }
  float mean[3];
  for (uint8_t axis = 0; axis < 3; ++axis) mean[axis] = sum[axis] / static_cast<float>(count);
  float mean_gyro = sum_gyro / static_cast<float>(count);

  // 第二遍求标准差，判断车辆是否真的静止
  float var[3] = {0.0f, 0.0f, 0.0f};
  for (uint8_t i = 0; i < count; ++i) {
    for (uint8_t axis = 0; axis < 3; ++axis) {
      float d = static_cast<float>(samples[i].accel_mg[axis]) - mean[axis];
      var[axis] += d * d;
    }
  }
  float max_std = 0.0f;
  for (uint8_t axis = 0; axis < 3; ++axis) {
    float std = sqrtf(var[axis] / static_cast<float>(count));
    if (std > max_std) max_std = std;
  }
  float norm = sqrtf(mean[0] * mean[0] + mean[1] * mean[1] + mean[2] * mean[2]);

  out.pitch_zero_deg10 = atan2f(-mean[0], mean[2]) * kRadToDeg10;
  out.roll_zero_deg10 = atan2f(mean[1], mean[2]) * kRadToDeg10;
  out.gyro_bias_mrad_s = mean_gyro;
  out.accel_norm_mg = norm;
  out.max_std_mg = max_std;
  out.valid = fabsf(norm - 1000.0f) < 50.0f && max_std < 10.0f;
  return out.valid;
}

bool solveImuScale(float integrated_rad, float expected_rad, float duration_s, ImuSpinFit& out) {
  out = ImuSpinFit{};
  out.integrated_rad = integrated_rad;
  if (duration_s < 30.0f) return false;
  if (fabsf(expected_rad) < kPi) return false;
  if (fabsf(integrated_rad) < 1.0e-4f) return false;
  float scale = expected_rad / integrated_rad * 1000.0f;
  if (scale < 800.0f || scale > 1200.0f) return false;
  out.scale_pm = scale;
  out.valid = true;
  return true;
}