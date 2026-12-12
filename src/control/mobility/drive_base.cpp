/**
 * @file src/control/mobility/drive_base.cpp
 * @brief 差速底盘实现：速度规划、差速运动学和电机输出换算。
 */
#include "control/mobility/drive_base.h"

namespace {

const uint32_t kMaxDtUs = 100000UL;  // 两次更新之间的最长间隔，100 ms

/**
 * @brief 让 x 按限定的步长逼近 target。
 * @param[in] x 当前值。
 * @param[in] target 目标值。
 * @param[in] step_up 增大时每步允许的最大变化量。
 * @param[in] step_down 减小时每步允许的最大变化量。
 * @return 逼近一步后的值。
 */
inline int32_t approach(int32_t x, int32_t target, int32_t step_up, int32_t step_down) {
  int32_t d = target - x;
  if (d > 0) return d > step_up ? x + step_up : target;
  if (d < 0) return -d > step_down ? x - step_down : target;
  return x;
}

/**
 * @brief 按加速度和减速度的限制，让速度的大小逼近目标速度。
 * @param[in] current 当前速度，带方向。
 * @param[in] target 目标速度，带方向。
 * @param[in] step_up 每步允许的最大加速量。
 * @param[in] step_down 每步允许的最大减速量。
 * @return 限制后的速度。
 * @note current 为 0 时按目标的方向起步；换向时先减速到 0。
 */
int32_t limitRate(int32_t current, int32_t target, int32_t step_up, int32_t step_down) {
  int32_t magnitude = current < 0 ? -current : current;
  int32_t target_magnitude = target < 0 ? -target : target;
  if (current != 0 && target != 0 && (current < 0) != (target < 0)) {
    // 换向：先按减速度的限制减小到 0，下一个周期再按目标的方向起步
    magnitude = magnitude > step_down ? magnitude - step_down : 0;
  } else {
    magnitude = approach(magnitude, target_magnitude, step_up, step_down);
  }
  if (magnitude == 0) return 0;
  bool negative = current != 0 ? current < 0 : target < 0;
  return negative ? -magnitude : magnitude;
}

/**
 * @brief 把轮速换算成电机输出。
 * @param[in] wheel_um_s 轮速，单位 µm/s。
 * @param[in] calib 该轮的标定参数。
 * @param[in] max_um_s 最大车速，单位 µm/s。
 * @return 电机输出，单位千分比，带方向。
 * @note 输出 = 死区补偿 + 增益 × |轮速| / 最大车速。
 */
int16_t wheelOutput(int32_t wheel_um_s, const WheelCalib& calib, int32_t max_um_s) {
  if (wheel_um_s == 0 || max_um_s <= 0) return 0;
  int32_t magnitude = static_cast<int32_t>(calib.deadband_pm);
  // ratio 是轮速与最大车速之比（千分比），超过 1000 时按 1000 计算
  int32_t ratio = static_cast<int32_t>(
      (static_cast<int64_t>(wheel_um_s < 0 ? -wheel_um_s : wheel_um_s) * 1000) / max_um_s);
  if (ratio > 1000) ratio = 1000;
  magnitude += static_cast<int32_t>(static_cast<int32_t>(calib.gain_pm) * ratio / 1000);
  if (magnitude > 1000) magnitude = 1000;
  return static_cast<int16_t>(wheel_um_s > 0 ? magnitude : -magnitude);
}

}  // namespace

DriveBase::DriveBase(hal::DcMotor& left, hal::DcMotor& right, IOdometry* odom)
    : left_(left), right_(right), odom_(odom) {}

void DriveBase::begin() {
  left_.begin();
  right_.begin();
  left_.setPower(0);
  right_.setPower(0);
}

void DriveBase::setCalib(const WheelCalib& left, const WheelCalib& right) {
  calib_[0] = left;
  calib_[1] = right;
}

void DriveBase::setMaxSpeed(int16_t max_speed_mm_s) {
  if (max_speed_mm_s > 0) max_speed_um_s_ = static_cast<int32_t>(max_speed_mm_s) * 1000;
}

void DriveBase::setAccel(int16_t accel_mm_s2, int16_t decel_mm_s2) {
  accel_mm_s2_ = accel_mm_s2;
  decel_mm_s2_ = decel_mm_s2;
}

void DriveBase::setTurnAccel(int16_t accel_deg_s2, int16_t decel_deg_s2) {
  turn_accel_deg_s2_ = accel_deg_s2;
  turn_decel_deg_s2_ = decel_deg_s2;
}

void DriveBase::setTarget(int16_t v_mm_s, int16_t omega_mrad_s) {
  target_v_mm_s_ = v_mm_s;
  target_w_mrad_s_ = omega_mrad_s;
  if (!engaged_) {
    // 从手动直接输出回到速度控制：从停止状态重新起步
    engaged_ = true;
    v_um_s_ = 0;
    w_urad_s_ = 0;
    started_ = false;
  }
}

void DriveBase::setSpeedScale(uint16_t per_mille) {
  speed_scale_pm_ = per_mille > 1000 ? 1000 : per_mille;
}

void DriveBase::halt() {
  target_v_mm_s_ = 0;
  target_w_mrad_s_ = 0;
  v_um_s_ = 0;
  w_urad_s_ = 0;
  wheel_um_s_[0] = 0;
  wheel_um_s_[1] = 0;
  engaged_ = true;
  started_ = false;
  left_.setPower(0);
  right_.setPower(0);
}

void DriveBase::setRawOutput(int16_t left_pm, int16_t right_pm) {
  engaged_ = false;
  v_um_s_ = 0;
  w_urad_s_ = 0;
  wheel_um_s_[0] = 0;
  wheel_um_s_[1] = 0;
  left_.setPower(left_pm);
  right_.setPower(right_pm);
}

bool DriveBase::setWheelOutput(uint8_t wheel, int16_t per_mille) {
  // 先停掉全部四个轮子，再单独驱动目标轮，保证只有这一个轮子转动
  engaged_ = false;
  v_um_s_ = 0;
  w_urad_s_ = 0;
  wheel_um_s_[0] = 0;
  wheel_um_s_[1] = 0;
  left_.setPower(0);
  right_.setPower(0);
  switch (wheel) {
    case 0:  // 右后
      return right_.setWheelPower(1, per_mille);
    case 1:  // 右前
      return right_.setWheelPower(0, per_mille);
    case 2:  // 左前
      return left_.setWheelPower(0, per_mille);
    case 3:  // 左后
      return left_.setWheelPower(1, per_mille);
    default:
      return false;
  }
}

int16_t DriveBase::wheelMmS(bool right) const {
  return static_cast<int16_t>(wheel_um_s_[right ? 1 : 0] / 1000);
}

bool DriveBase::isMoving() const {
  return v_um_s_ != 0 || w_urad_s_ != 0 || target_v_mm_s_ != 0 || target_w_mrad_s_ != 0;
}

void DriveBase::writeMotors() {
  // 左右轮的指令速度（µm/s）：ω（µrad/s）× B（mm）/ 2000
  int32_t half = (w_urad_s_ / 2) * static_cast<int32_t>(wheel_base_mm_) / 1000;
  wheel_um_s_[0] = v_um_s_ - half;
  wheel_um_s_[1] = v_um_s_ + half;
  left_.setPower(wheelOutput(wheel_um_s_[0], calib_[0], max_speed_um_s_));
  right_.setPower(wheelOutput(wheel_um_s_[1], calib_[1], max_speed_um_s_));
}

void DriveBase::update(uint32_t now_us) {
  if (!engaged_) return;  // 手动直接输出时不改写电机

  uint32_t dt = 0;
  if (started_) {
    dt = now_us - last_us_;
    if (dt > kMaxDtUs) dt = kMaxDtUs;
  }
  last_us_ = now_us;
  started_ = true;

  // 乘上速度上限后的目标
  int32_t tv = static_cast<int32_t>(static_cast<int32_t>(target_v_mm_s_) * 1000) *
               static_cast<int32_t>(speed_scale_pm_) / 1000;
  int32_t tw = static_cast<int32_t>(static_cast<int32_t>(target_w_mrad_s_) * 1000) *
               static_cast<int32_t>(speed_scale_pm_) / 1000;

  // 每个周期的速度变化量：上升受加速度限制，下降受减速度限制
  int32_t v_up = static_cast<int32_t>(accel_mm_s2_) * static_cast<int32_t>(dt) / 1000;
  int32_t v_down = static_cast<int32_t>(decel_mm_s2_) * static_cast<int32_t>(dt) / 1000;
  // 角速度：°/s² × 10000 = µrad/s²
  // 角速度变化量 = 角加速度(°/s²) × 时间(s)，再换算成 µrad/s（1° = 17453 µrad）
  int32_t w_up = static_cast<int32_t>(turn_accel_deg_s2_) * static_cast<int32_t>(dt) / 1000 * 17453 / 1000;
  int32_t w_down = static_cast<int32_t>(turn_decel_deg_s2_) * static_cast<int32_t>(dt) / 1000 * 17453 / 1000;

  // 加减速的限制作用在速度的大小上：后退时速度从 -200 变到 -190 也是减速。
  // 速度过零时按目标速度的方向重新起步。
  v_um_s_ = limitRate(v_um_s_, tv, v_up, v_down);
  w_urad_s_ = limitRate(w_urad_s_, tw, w_up, w_down);

  writeMotors();
  odom_->update(now_us, wheel_um_s_[0], wheel_um_s_[1]);
}
