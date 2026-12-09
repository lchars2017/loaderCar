/**
 * @file src/control/perception/attitude.cpp
 * @brief 姿态估计的实现：陀螺零偏校准、航向积分与融合、重力方向倾角。
 */
#include "control/perception/attitude.h"

#include <math.h>

#include "config/calib.h"
#include "config/config.h"
#include "config/config_table.h"

namespace {

const float kPi = 3.14159265f;

/** @brief 连续读取失败这么多次之后认为传感器失效（每 20 ms 一次，共 100 ms）。 */
const uint8_t kFailLimit = 5;

/** @brief 零偏校准时读取的样本数。 */
const uint8_t kCalibSamples = 32;

/** @brief 角速度超过这个值时认为样本不可信（量程是 ±250 °/s，约 4363 mrad/s）。 */
const int16_t kRateMaxMradS = 4200;

/** @brief 加速度低通滤波的系数。 */
const float kAccelAlpha = 0.05f;

/** @brief 加速度模长在这个范围之外时，认为受到了线加速度或冲击，冻结倾角（mg）。 */
const float kAccelMinMg = 850.0f;
const float kAccelMaxMg = 1150.0f;

/** @brief 1 rad 换算成 0.1°。 */
const float kRadToDeg10 = 572.9578f;

/** @brief 读取陀螺仪绕竖直轴的角速度，换算成「逆时针为正」，单位 mrad/s。 */
int16_t yawRate(const hal::ImuSample& s) {
  int16_t raw = s.gyro_mrad_s[robot::ImuMount::kYawAxis < 3 ? robot::ImuMount::kYawAxis : 2];
  return static_cast<int16_t>(raw * robot::ImuMount::kYawSign);
}

}  // namespace

float wrapAnglePi(float angle) {
  angle -= 2.0f * kPi * floorf((angle + kPi) / (2.0f * kPi));
  return angle;
}

void AttitudeEstimator::begin() {
  imu_.begin();
  if (cal::valid(cal::Category::ImuGyro)) {
    bias_mrad_s_ = static_cast<int16_t>(cal::get(cal::Id::imu_gyro_bias_mrad_s));
  } else {
    bias_mrad_s_ = static_cast<int16_t>(cfg::get(cfg::Id::imu_gyro_bias_z_mrad_s));
  }
}

int16_t AttitudeEstimator::correctedRate(const hal::ImuSample& s) const {
  float raw = static_cast<float>(yawRate(s));
  if (cal::valid(cal::Category::ImuGyro)) {
    float bias = static_cast<float>(cal::get(cal::Id::imu_gyro_bias_mrad_s));
    float scale = static_cast<float>(cal::get(cal::Id::imu_gyro_scale_pm)) / 1000.0f;
    float rate = (raw - bias) * scale;
    if (rate > 32767.0f) rate = 32767.0f;
    if (rate < -32768.0f) rate = -32768.0f;
    return static_cast<int16_t>(rate);
  }
  return static_cast<int16_t>(raw - bias_mrad_s_);
}

bool AttitudeEstimator::calibrate() {
  hal::ImuSample s;
  int32_t sum = 0;
  for (uint8_t i = 0; i < kCalibSamples; ++i) {
    if (!imu_.read(s)) return false;
    sum += yawRate(s);
  }
  bias_mrad_s_ = static_cast<int16_t>(sum / kCalibSamples);
  cfg::set(cfg::Id::imu_gyro_bias_z_mrad_s, bias_mrad_s_);  // 保存下来，下次上电可以直接使用
  return true;
}

void AttitudeEstimator::update(uint32_t now_ms, float wheel_heading_rad) {
  hal::ImuSample s;
  // 读取失败时 s 的内容是不确定的，后面不能使用它
  s.gyro_mrad_s[0] = s.gyro_mrad_s[1] = s.gyro_mrad_s[2] = 0;
  s.accel_mg[0] = s.accel_mg[1] = 0;
  s.accel_mg[2] = 1000;
  s.t_us = 0;
  bool read_ok = imu_.read(s);
  if (read_ok) {
    fail_count_ = 0;
    last_ok_ms_ = now_ms;
    last_sample_ = s;
    has_sample_ = true;
    attitude_.rate_mrad_s = correctedRate(s);
  } else {
    if (fail_count_ < kFailLimit) ++fail_count_;
    attitude_.rate_mrad_s = 0;
  }
  // 角速度超出量程说明样本不可信，按传感器失效处理
  if (attitude_.rate_mrad_s > kRateMaxMradS || attitude_.rate_mrad_s < -kRateMaxMradS) {
    fail_count_ = kFailLimit;
    attitude_.rate_mrad_s = 0;
  }

  // 加速度模长明显偏离 1 g 时说明正在加减速或受到冲击，冻结倾角，避免误判坡道。
  // 用原始样本判断，避免低通滤波把冲击平滑掉之后又更新倾角。
  float raw_norm = sqrtf(static_cast<float>(s.accel_mg[0]) * s.accel_mg[0] +
                        static_cast<float>(s.accel_mg[1]) * s.accel_mg[1] +
                        static_cast<float>(s.accel_mg[2]) * s.accel_mg[2]);
  bool accel_ok = read_ok && raw_norm >= kAccelMinMg && raw_norm <= kAccelMaxMg;
  // 加速度低通滤波。传感器失效或受到冲击时保持上一次的值。
  if (accel_ok) {
    accel_x_mg_ += kAccelAlpha * (static_cast<float>(s.accel_mg[0]) - accel_x_mg_);
    accel_y_mg_ += kAccelAlpha * (static_cast<float>(s.accel_mg[1]) - accel_y_mg_);
    accel_z_mg_ += kAccelAlpha * (static_cast<float>(s.accel_mg[2]) - accel_z_mg_);
  }
  // 芯片的 x 轴指向车头、z 轴向上时：车头上仰，重力在 x 轴上的分量为负
  if (accel_ok) {
    float pitch = atan2f(-accel_x_mg_, accel_z_mg_) * kRadToDeg10;
    float roll = atan2f(accel_y_mg_, accel_z_mg_) * kRadToDeg10;
    if (cal::valid(cal::Category::ImuLevel)) {
      pitch -= static_cast<float>(cal::get(cal::Id::imu_pitch_zero_deg10));
      roll -= static_cast<float>(cal::get(cal::Id::imu_roll_zero_deg10));
    }
    attitude_.pitch_deg10 = static_cast<int16_t>(pitch);
    attitude_.roll_deg10 = static_cast<int16_t>(roll);
  }
  int32_t ramp = cfg::get(cfg::Id::ramp_pitch_deg10);
  attitude_.on_ramp = attitude_.pitch_deg10 >= ramp || attitude_.pitch_deg10 <= -ramp;

  attitude_.imu_used = fail_count_ < kFailLimit;
  if (!started_) {
    // 第一次更新：以编码器航向为起点
    started_ = true;
    attitude_.heading_rad = wheel_heading_rad;
  } else if (attitude_.imu_used) {
    float dt = static_cast<float>(now_ms - last_update_ms_) * 0.001f;
    if (dt > 0.2f) dt = 0.2f;  // 中间停顿过久时不积分
    // 陀螺仪积分
    attitude_.heading_rad += static_cast<float>(attitude_.rate_mrad_s) * 0.001f * dt;
    // 用编码器差速航向慢慢修正漂移。修正力度是每秒千分之几（配置项 imu_heading_trust_pm）
    float error = wrapAnglePi(wheel_heading_rad - attitude_.heading_rad);
    attitude_.heading_rad += error * static_cast<float>(cfg::get(cfg::Id::imu_heading_trust_pm)) * 0.001f * dt;
  } else {
    // 陀螺仪失效：降级为编码器航向
    attitude_.heading_rad = wheel_heading_rad;
  }
  attitude_.heading_rad = wrapAnglePi(attitude_.heading_rad);
  last_update_ms_ = now_ms;
}

bool AttitudeEstimator::healthy(uint32_t now_ms) const {
  return started_ && static_cast<int32_t>(now_ms - last_ok_ms_) < 100 && fail_count_ < kFailLimit;
}
