/**
 * @file src/control/mobility/odometry.cpp
 * @brief 里程计实现：按指令速度积分或按编码器计数推算位姿。
 */
#include "control/mobility/odometry.h"

#include <math.h>

namespace {

// 两次更新之间的最长间隔。超过时按这个值计算，避免长时间停顿后一次积分出很大的位移。
const uint32_t kMaxDtUs = 100000UL;  // 100 ms

}  // namespace

void TimeOdometry::reset(const Pose& p) {
  pose_ = p;
  started_ = false;
}

void TimeOdometry::update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) {
  if (!started_) {
    last_us_ = now_us;
    started_ = true;
    return;
  }
  uint32_t dt = now_us - last_us_;  // 无符号数相减，计数溢出时结果仍然正确
  last_us_ = now_us;
  if (dt > kMaxDtUs) return;

  // 左右轮速度（µm/s）→ 车体速度（mm/s）和角速度（rad/s）
  float v = 0.5e-3f * static_cast<float>(wl_um_s + wr_um_s);
  float w = 1.0e-3f * static_cast<float>(wr_um_s - wl_um_s) / static_cast<float>(wheel_base_mm_);
  float dt_s = 1.0e-6f * static_cast<float>(dt);

  float dtheta = w * dt_s;
  // 用这一段起止朝向的平均值计算位移的方向
  float ds = v * dt_s;
  pose_.theta_rad += dtheta;
  pose_.x_mm += ds * cosf(pose_.theta_rad - 0.5f * dtheta);
  pose_.y_mm += ds * sinf(pose_.theta_rad - 0.5f * dtheta);
}

void EncoderOdometry::setup(hal::Encoder* left, hal::Encoder* right, bool left_invert, bool right_invert) {
  left_ = left;
  right_ = right;
  left_invert_ = left_invert;
  right_invert_ = right_invert;
  started_ = false;
}

void EncoderOdometry::reset(const Pose& p) {
  pose_ = p;
  started_ = false;
}

int32_t EncoderOdometry::delta(int32_t now, int32_t& last) {
  int32_t d = now - last;
  last = now;
  return d;
}

void EncoderOdometry::update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) {
  (void)now_us;
  (void)wl_um_s;
  (void)wr_um_s;
  int32_t left = left_ != 0 ? left_->read() : 0;
  int32_t right = right_ != 0 ? right_->read() : 0;
  if (!started_) {
    last_left_ = left;
    last_right_ = right;
    started_ = true;
    return;
  }
  float ds_l = static_cast<float>(delta(left, last_left_)) * mm_per_count_;
  float ds_r = static_cast<float>(delta(right, last_right_)) * mm_per_count_;
  if (left_invert_) ds_l = -ds_l;
  if (right_invert_) ds_r = -ds_r;

  float ds = 0.5f * (ds_l + ds_r);
  float dtheta = (ds_r - ds_l) / static_cast<float>(wheel_base_mm_);
  pose_.x_mm += ds * cosf(pose_.theta_rad + 0.5f * dtheta);
  pose_.y_mm += ds * sinf(pose_.theta_rad + 0.5f * dtheta);
  pose_.theta_rad += dtheta;
}
