/**
 * @file src/control/mobility/odometry.h
 * @brief 里程计：推算小车的位姿。
 * @details
 * 现在没有编码器时使用 TimeOdometry（按指令速度积分）；硬件上有编码器时
 * 使用 EncoderOdometry。两者的接口相同，底盘和轨迹执行不关心用的是哪一种。
 */
#pragma once

#include <stdint.h>

#include "hal/hal.h"

/** @brief 车体在场地上的位姿。 */
struct Pose {
  float x_mm;      ///< 车体中心的 x 坐标，单位 mm
  float y_mm;      ///< 车体中心的 y 坐标，单位 mm
  float theta_rad; ///< 车头朝向，单位 rad，逆时针为正
};

/** @brief 里程计的抽象接口。 */
class IOdometry {
 public:
  /**
   * @brief 用新的轮速更新位姿。
   * @param[in] now_us 当前时刻，单位 µs。
   * @param[in] wl_um_s 左轮速度，单位 µm/s。
   * @param[in] wr_um_s 右轮速度，单位 µm/s。
   * @note 由底盘每个控制周期调用一次。
   */
  virtual void update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) = 0;

  /**
   * @brief 读取当前推算的位姿。
   * @return 当前位姿。
   */
  virtual Pose pose() const = 0;

  /**
   * @brief 把位姿设置为指定值，并丢弃之前的积分基准。
   * @param[in] p 新的位姿。
   */
  virtual void reset(const Pose& p) = 0;
};

/**
 * @brief 按指令速度积分推算位姿。
 * @details 积分时使用实际的时间间隔，不按周期次数乘固定周期。
 */
class TimeOdometry : public IOdometry {
 public:
  /**
   * @brief 设置轮距。
   * @param[in] wheel_base_mm 左右轮中心距，单位 mm。
   */
  void setWheelBaseMm(int16_t wheel_base_mm) { wheel_base_mm_ = wheel_base_mm; }

  /**
   * @brief 用新的轮速更新位姿。
   * @param[in] now_us 当前时刻，单位 µs。
   * @param[in] wl_um_s 左轮速度，单位 µm/s。
   * @param[in] wr_um_s 右轮速度，单位 µm/s。
   */
  void update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) override;

  /**
   * @brief 读取当前推算的位姿。
   * @return 当前位姿。
   */
  Pose pose() const override { return pose_; }

  /**
   * @brief 把位姿设置为指定值，并重新开始积分。
   * @param[in] p 新的位姿。
   */
  void reset(const Pose& p) override;

 private:
  Pose pose_ = {0.0f, 0.0f, 0.0f};
  uint32_t last_us_ = 0;
  bool started_ = false;
  int16_t wheel_base_mm_ = 200;
};

/**
 * @brief 用左右两侧编码器的计数推算位姿。
 */
class EncoderOdometry : public IOdometry {
 public:
  /**
   * @brief 指定使用的编码器。
   * @param[in] left 左轮编码器，可以为空指针。
   * @param[in] right 右轮编码器，可以为空指针。
   * @param[in] left_invert true 表示左编码器的计数方向与前进方向相反。
   * @param[in] right_invert true 表示右编码器的计数方向与前进方向相反。
   * @note 空指针对应的编码器按没有计数处理。
   */
  void setup(hal::Encoder* left, hal::Encoder* right, bool left_invert, bool right_invert);

  /**
   * @brief 设置每个计数对应的行驶距离。
   * @param[in] mm_per_count 距离，单位 mm/计数；通常为 π × 轮子直径 / 每圈计数。
   */
  void setMmPerCount(float mm_per_count) { mm_per_count_ = mm_per_count; }

  /**
   * @brief 设置轮距。
   * @param[in] wheel_base_mm 左右轮中心距，单位 mm。
   */
  void setWheelBaseMm(int16_t wheel_base_mm) { wheel_base_mm_ = wheel_base_mm; }

  /**
   * @brief 读取编码器计数并更新位姿。
   * @param[in] now_us 当前时刻，单位 µs；本实现不使用。
   * @param[in] wl_um_s 左轮指令速度，单位 µm/s；本实现不使用。
   * @param[in] wr_um_s 右轮指令速度，单位 µm/s；本实现不使用。
   */
  void update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) override;

  /**
   * @brief 读取当前推算的位姿。
   * @return 当前位姿。
   */
  Pose pose() const override { return pose_; }

  /**
   * @brief 把位姿设置为指定值，并重新开始计数。
   * @param[in] p 新的位姿。
   */
  void reset(const Pose& p) override;

 private:
  /**
   * @brief 计算计数增量并更新上一次的值。
   * @param[in] now 本次计数。
   * @param[in,out] last 上一次计数，函数返回时更新为 now。
   * @return 计数增量，处理了计数溢出。
   */
  int32_t delta(int32_t now, int32_t& last);

  hal::Encoder* left_ = 0;
  hal::Encoder* right_ = 0;
  bool left_invert_;
  bool right_invert_;
  float mm_per_count_ = 0.1f;
  int16_t wheel_base_mm_ = 200;
  Pose pose_ = {0.0f, 0.0f, 0.0f};
  int32_t last_left_ = 0;
  int32_t last_right_ = 0;
  bool started_ = false;
};