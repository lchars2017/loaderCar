/**
 * @file test/unit/test_calib_imu.cpp
 * @brief IMU 标定算法测试：水平零位、陀螺零偏和比例因子的反演与拒绝条件。
 */
#include <math.h>

#include "control/calibration/imu_calib.h"
#include "test/framework/test.h"

namespace {

const float kDegToRad = 0.0174532925f;

/**
 * @brief 生成一个带安装倾角的静止样本。
 * @param[in] pitch_deg 安装俯仰角，度。
 * @param[in] roll_deg 安装横滚角，度。
 * @param[in] gyro 陀螺 z 轴输出，mrad/s。
 * @param[in] noise 叠加到三轴加速度的固定噪声，mg。
 * @return 采样。
 */
ImuLevelSample makeSample(float pitch_deg, float roll_deg, int16_t gyro, int16_t noise) {
  float p = pitch_deg * kDegToRad;
  float r = roll_deg * kDegToRad;
  ImuLevelSample s;
  s.accel_mg[0] = static_cast<int16_t>(-1000.0f * sinf(p) + noise);
  s.accel_mg[1] = static_cast<int16_t>(1000.0f * sinf(r) - noise);
  s.accel_mg[2] = static_cast<int16_t>(1000.0f * cosf(p) * cosf(r));
  s.gyro_mrad_s_z = gyro;
  return s;
}

}  // namespace

TEST(calib_imu, recovers_level_zero_and_bias) {
  ImuLevelSample samples[100];
  for (uint8_t i = 0; i < 100; ++i) {
    int16_t noise = static_cast<int16_t>((i * 7) % 5) - 2;
    samples[i] = makeSample(3.0f, -1.5f, 25, noise);
  }
  ImuLevelFit fit;
  CHECK(solveImuLevel(samples, 100, fit));
  CHECK(fit.valid);
  CHECK_NEAR(30.0, fit.pitch_zero_deg10, 1.0);
  CHECK_NEAR(-15.0, fit.roll_zero_deg10, 1.0);
  CHECK_NEAR(25.0, fit.gyro_bias_mrad_s, 1.0);
  CHECK_NEAR(1000.0, fit.accel_norm_mg, 20.0);
}

TEST(calib_imu, rejects_samples_that_are_not_still) {
  ImuLevelSample samples[100];
  for (uint8_t i = 0; i < 100; ++i) {
    samples[i] = makeSample(0.0f, 0.0f, 0, 0);
    // 交替 ±60 mg 的噪声会让标准差超过门限
    samples[i].accel_mg[0] = (i & 1) ? 60 : -60;
  }
  ImuLevelFit fit;
  CHECK(!solveImuLevel(samples, 100, fit));
  CHECK(!fit.valid);
}

TEST(calib_imu, rejects_wrong_gravity_magnitude) {
  ImuLevelSample samples[20];
  for (uint8_t i = 0; i < 20; ++i) {
    samples[i] = makeSample(0.0f, 0.0f, 0, 0);
    samples[i].accel_mg[2] = 1200;
  }
  ImuLevelFit fit;
  CHECK(!solveImuLevel(samples, 20, fit));
}

TEST(calib_imu, recovers_gyro_scale) {
  // 陀螺读数偏大 3%，积分角度是实际角度的 1/1.03
  const float expected = 3.0f * 2.0f * 3.14159265f;
  const float integrated = expected / 1.03f;
  ImuSpinFit fit;
  CHECK(solveImuScale(integrated, expected, 60.0f, fit));
  CHECK(fit.valid);
  CHECK_NEAR(1030.0, fit.scale_pm, 2.0);
}

TEST(calib_imu, rejects_short_or_small_spin) {
  ImuSpinFit fit;
  CHECK(!solveImuScale(1.0f, 2.0f * 3.14159265f, 10.0f, fit));
  CHECK(!solveImuScale(0.5f, 0.5f, 60.0f, fit));
  CHECK(!solveImuScale(0.0f, 2.0f * 3.14159265f, 60.0f, fit));
}