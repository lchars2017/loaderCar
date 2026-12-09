/**
 * @file src/control/perception/attitude.h
 * @brief 姿态估计：用 MPU6050 的陀螺仪积分航向，用加速度计求坡道的俯仰角和横滚角。
 * @details
 * - 航向角速度以陀螺仪为主，减去上电时校准的零偏。
 * - 航向角由角速度积分得到，并用编码器差速算出的航向慢慢修正漂移。
 *   陀螺仪失效时改用编码器航向。
 * - 俯仰角和横滚角由低通滤波后的加速度计算（重力方向）。加速度的大小偏离 1 g
 *   较多时，说明车辆正在加减速或者受到冲击，这时不更新倾角。
 * - 加速度计不用于位置积分。
 */
#pragma once

#include <stdint.h>

#include "hal/hal.h"

/** @brief 姿态估计的结果。 */
struct Attitude {
  float heading_rad;        ///< 航向角，rad，逆时针为正
  int16_t rate_mrad_s;      ///< 航向角速度，mrad/s，已经去掉零偏
  int16_t pitch_deg10;      ///< 俯仰角，0.1°，车头上仰为正
  int16_t roll_deg10;       ///< 横滚角，0.1°，左倾为正
  bool imu_used;            ///< 航向角当前是否来自陀螺仪（false 表示已经降级为编码器航向）
  bool on_ramp;             ///< 俯仰角超过配置的阈值，认为在坡道上
};

/** @brief 姿态估计器。 */
class AttitudeEstimator {
 public:
  /**
   * @brief 构造姿态估计器。
   * @param[in] imu 姿态传感器。
   */
  explicit AttitudeEstimator(hal::Imu& imu) : imu_(imu) {}

  /** @brief 初始化传感器。 */
  void begin();

  /**
   * @brief 校准陀螺仪的零偏。校准时小车必须静止。
   * @return 传感器读取成功时返回 true，并把零偏写入配置项 imu_gyro_bias_z_mrad_s。
   */
  bool calibrate();

  /**
   * @brief 读入一次采样并更新姿态。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @param[in] wheel_heading_rad 用编码器（或者指令速度）推算出的航向角，rad。
   */
  void update(uint32_t now_ms, float wheel_heading_rad);

  /**
   * @brief 判断姿态传感器是否正常。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @return 最近 100 ms 内成功读取过采样时返回 true。
   */
  bool healthy(uint32_t now_ms) const;

  /** @brief 读取当前的姿态。 */
  Attitude attitude() const { return attitude_; }

  /** @brief 航向角，rad。 */
  float headingRad() const { return attitude_.heading_rad; }

  /**
   * @brief 设置航向角的起点，例如用参考面重置航向时。
   * @param[in] heading_rad 新的航向角，rad。
   */
  void setHeading(float heading_rad) { attitude_.heading_rad = heading_rad; }

  /** @brief 最近一次成功读取的原始样本，供标定会话使用。 */
  hal::ImuSample lastRawSample() const { return last_sample_; }

  /** @brief 是否已经成功读取过样本。 */
  bool hasSample() const { return has_sample_; }

 private:
  /**
   * @brief 取出去掉零偏并乘上比例后的航向角速度。
   * @param[in] s 原始样本。
   * @return 航向角速度，mrad/s。
   * @note 标定块中的 ImuGyro 有效时优先使用标定值，否则使用上电校准时写入的零偏。
   */
  int16_t correctedRate(const hal::ImuSample& s) const;

  hal::Imu& imu_;               ///< 姿态传感器
  Attitude attitude_ = {0.0f, 0, 0, 0, false, false};  ///< 当前的姿态
  int16_t bias_mrad_s_ = 0;     ///< 陀螺仪 z 轴的零偏，mrad/s
  hal::ImuSample last_sample_ = {}; ///< 最近一次成功读取的原始样本
  bool has_sample_ = false;     ///< 是否已经成功读取过样本
  float accel_x_mg_ = 0.0f;     ///< 低通滤波后的 x 轴加速度，mg
  float accel_y_mg_ = 0.0f;     ///< 低通滤波后的 y 轴加速度，mg
  float accel_z_mg_ = 1000.0f;  ///< 低通滤波后的 z 轴加速度，mg
  uint32_t last_ok_ms_ = 0;     ///< 最近一次读取成功的时刻
  uint32_t last_update_ms_ = 0; ///< 上一次更新的时刻
  uint8_t fail_count_ = 0;      ///< 连续读取失败的次数
  bool started_ = false;        ///< 已经有过第一次更新
};

/**
 * @brief 把角度（rad）折算到 (-π, π]。
 * @param[in] angle 角度，rad。
 * @return 折算后的角度，rad。
 */
float wrapAnglePi(float angle);
