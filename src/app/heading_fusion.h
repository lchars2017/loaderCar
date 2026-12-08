/**
 * @file src/app/heading_fusion.h
 * @brief 航向融合里程计：位置来自车轮里程，航向角来自陀螺仪与编码器的融合。
 * @details
 * 车轮里程（编码器，或者没有编码器时按指令速度推算）给出位置和航向角；
 * 姿态估计器用陀螺仪积分航向，并用车轮航向修正漂移。这个类把两者合起来：
 * 位置仍然取车轮里程的结果，航向角取融合后的值。行驶控制中的原地转向、
 * 弧线行驶都用这个航向角，所以转向的精度不再依赖车轮打滑和轮径误差。
 *
 * @note 位置是用车轮里程自己的航向角积分得到的，没有用融合后的航向角重新计算。
 */
#pragma once

#include "control/mobility/odometry.h"
#include "control/perception/attitude.h"

/** @brief 航向融合里程计。 */
class HeadingFusionOdometry : public IOdometry {
 public:
  /**
   * @brief 构造航向融合里程计。
   * @param[in] attitude 姿态估计器，负责航向角。
   * @note 车轮里程计要在 begin() 之前用 setWheels() 指定。
   */
  explicit HeadingFusionOdometry(AttitudeEstimator& attitude) : attitude_(attitude) {}

  /**
   * @brief 指定车轮里程计。
   * @param[in] wheels 车轮里程计，负责位置；调用期间必须一直有效。
   */
  void setWheels(IOdometry* wheels) { wheels_ = wheels; }

  /**
   * @brief 读取车轮里程计自己的位姿（航向角没有经过融合）。
   * @return 车轮里程计的位姿；还没有指定车轮里程计时返回零位姿。
   */
  Pose wheelPose() const { return wheels_ != 0 ? wheels_->pose() : Pose{0.0f, 0.0f, 0.0f}; }

  /** @brief 把两个里程计的航向角都设置为零，位置也归零。 */
  void begin();

  /**
   * @brief 推进一个控制周期。
   * @param[in] now_us 当前时刻，单位 µs。
   * @param[in] wl_um_s 左轮的指令速度，µm/s。
   * @param[in] wr_um_s 右轮的指令速度，µm/s。
   */
  void update(uint32_t now_us, int32_t wl_um_s, int32_t wr_um_s) override;

  /**
   * @brief 读取融合后的位姿。
   * @return 位置来自车轮里程，航向角来自姿态估计器。
   */
  Pose pose() const override;

  /**
   * @brief 设置位姿的起点。
   * @param[in] p 新的位姿。
   */
  void reset(const Pose& p) override;

 private:
  IOdometry* wheels_ = 0;           ///< 车轮里程计
  AttitudeEstimator& attitude_;      ///< 姿态估计器
  uint32_t last_us_ = 0;             ///< 上一次更新的时刻，µs
  bool started_ = false;             ///< 已经有过第一次更新
};
