/**
 * @file src/control/calibration/imu_calib.h
 * @brief MPU6050 半自动标定：水平安装零位、陀螺零偏和比例因子。
 * @details
 * 水平零位：车停在水平台上静止采样，由平均重力方向求 pitch/roll 零位；
 * 陀螺零偏：同一批样本的 z 轴平均角速度；
 * 比例因子：原地转已知角度，用积分角速度与已知角度的比值求刻度。
 *
 * 水平零位只修正安装倾角；如果整车停在斜坡上校准，会把坡道角度误当成零位。
 */
#pragma once

#include <stdint.h>

/** @brief 一个静止姿态采样。 */
struct ImuLevelSample {
  int16_t accel_mg[3];    ///< 三轴加速度，mg
  int16_t gyro_mrad_s_z;  ///< 陀螺 z 轴角速度，mrad/s
};

/** @brief 水平零位标定的结果。 */
struct ImuLevelFit {
  float pitch_zero_deg10;  ///< 俯仰安装零位，0.1°
  float roll_zero_deg10;   ///< 横滚安装零位，0.1°
  float gyro_bias_mrad_s;  ///< 陀螺 z 轴零偏，mrad/s
  float accel_norm_mg;     ///< 平均重力模长，mg
  float max_std_mg;        ///< 三轴中最大的标准差，mg
  bool valid;              ///< 静止、模长和噪声都满足要求时为 true
};

/** @brief 陀螺比例因子标定的结果。 */
struct ImuSpinFit {
  float scale_pm;        ///< 比例因子，千分比
  float integrated_rad;  ///< 扣除零偏后的积分角度，rad
  bool valid;            ///< 时长、角度和比例都在合理范围时为 true
};

/**
 * @brief 由静止样本求水平安装零位和陀螺零偏。
 * @param[in] samples 采样数组。
 * @param[in] count 采样个数，至少 10 个。
 * @param[out] out 标定结果。
 * @return 模长、噪声和样本数都满足要求时返回 true。
 * @note 判据：重力模长与 1 g 的偏差 < 50 mg，各轴标准差 < 10 mg。
 */
bool solveImuLevel(const ImuLevelSample* samples, uint8_t count, ImuLevelFit& out);

/**
 * @brief 由已知转角求陀螺比例因子。
 * @param[in] integrated_rad 扣除零偏后的积分角度，rad。
 * @param[in] expected_rad 实际转过的角度，rad，正负号与积分角一致。
 * @param[in] duration_s 采样时长，s。
 * @param[out] out 标定结果。
 * @return 时长 > 30 s、|expected_rad| > π 且比例在 800～1200 时返回 true。
 */
bool solveImuScale(float integrated_rad, float expected_rad, float duration_s, ImuSpinFit& out);