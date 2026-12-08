/**
 * @file src/app/heading_fusion.cpp
 * @brief 航向融合里程计的实现。
 */
#include "app/heading_fusion.h"

void HeadingFusionOdometry::begin() {
  const Pose origin = {0.0f, 0.0f, 0.0f};
  if (wheels_ != 0) wheels_->reset(origin);
  attitude_.setHeading(0.0f);
  started_ = false;
}

void HeadingFusionOdometry::update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) {
  // 车轮里程给出位置和它自己的航向角；姿态估计器读入一次陀螺仪采样并融合航向。
  // 第一次更新只建立基准，不读陀螺仪：那时 attitude 的上一次更新时刻还没有确定。
  if (wheels_ == 0) return;
  wheels_->update(now_us, wl_um_s, wr_um_s);
  if (!started_) {
    started_ = true;
    attitude_.setHeading(wheels_->pose().theta_rad);
  } else {
    attitude_.update(now_us / 1000UL, wheels_->pose().theta_rad);
  }
  last_us_ = now_us;
}

Pose HeadingFusionOdometry::pose() const {
  Pose p = wheels_ != 0 ? wheels_->pose() : Pose{0.0f, 0.0f, 0.0f};
  p.theta_rad = attitude_.headingRad();
  return p;
}

void HeadingFusionOdometry::reset(const Pose& p) {
  if (wheels_ != 0) wheels_->reset(p);
  attitude_.setHeading(p.theta_rad);
  started_ = false;
}
