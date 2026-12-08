/**
 * @file src/control/perception/perception.h
 * @brief 感知算法：从距离序列中检测地标，推算小车位姿，完成距离对位。
 * @details
 * 一个固定的超声波传感器只能测出波束方向上最近物体的距离（波束宽度约 15°）。
 * 它只能修正小车沿行驶方向的位置，横向偏移和朝向误差没有办法直接测量。
 */
#pragma once

#include <stdint.h>

#include "control/detection/range_probe.h"
#include "control/mobility/odometry.h"

// ---------------------------------------------------------------------------
// 地标检测
// ---------------------------------------------------------------------------
/** @brief 从距离序列中检测出的地标事件。 */
enum class Landmark : uint8_t {
  None = 0,
  ReachWall, ///< 距离不大于目标距离：到达墙面（或挡板）
  JumpNear,  ///< 距离突然变小：波束中的表面发生了变化
  JumpFar,   ///< 距离突然变大
  Stuck,     ///< 收到前进指令但距离不再减小：车体顶住了障碍
};

/** @brief 地标检测器。 */
class LandmarkDetector {
 public:
  /**
   * @brief 处理一个控制周期的距离读数。
   * @param[in] raw 中值滤波后的距离，用于跳变检测。
   * @param[in] filtered 低通滤波后的距离，用于到达墙面和顶住障碍的判断。
   * @param[in] v_mm_s 当前的指令车速，单位 mm/s，前进为正。
   * @return 检测到的地标；没有事件时返回 Landmark::None。
   * @note 只有来了新的样本时才可能产生事件。
   */
  Landmark update(const RangeReading& raw, const RangeReading& filtered, int16_t v_mm_s);

  /**
   * @brief 设置「到达墙面」的目标距离。
   * @param[in] target_mm 目标距离，单位 mm；0 表示不检测到达墙面。
   * @note 距离大于 target + 回差时重新武装，所以在阈值附近不会反复触发。
   */
  void setWallTarget(uint16_t target_mm) { wall_target_mm_ = target_mm; }

  /**
   * @brief 读取「到达墙面」的目标距离。
   * @return 目标距离，单位 mm。
   */
  uint16_t wallTarget() const { return wall_target_mm_; }

  /**
   * @brief 读取顶住障碍的连续样本数。
   * @return 样本数。
   */
  uint8_t stuckCount() const { return stuck_count_; }

  /**
   * @brief 清除历史样本。
   * @note 例如停车重新开始时调用。
   */
  void reset();

 private:
  uint16_t wall_target_mm_ = 0;
  bool wall_armed_ = true;

  uint32_t last_raw_ms_ = 0; ///< 已经处理过的最后一个中值样本的时刻
  bool have_prev_ = false;
  uint16_t prev_mm_ = 0;

  uint32_t last_filt_ms_ = 0;
  uint16_t prev_filt_mm_ = 0;
  uint8_t stuck_count_ = 0;
  bool forward_prev_ = false;  ///< 上一个周期是否在前进
  uint8_t warmup_left_ = 0;    ///< 顶住判断的预热期还剩几个样本
  bool baseline_ready_ = false;  ///< 预热期结束，已经记下比较的基准
};

// ---------------------------------------------------------------------------
// 位姿推算
// ---------------------------------------------------------------------------
/**
 * @brief 位姿推算：以里程计为基础，加上一维位置修正。
 */
class PoseEstimator {
 public:
  /**
   * @brief 把位姿设置为指定值，并清除位置修正量。
   * @param[in] p 新的位姿。
   */
  void reset(const Pose& p);

  /**
   * @brief 用里程计的位姿更新推算结果。
   * @param[in] odometry 里程计给出的位姿。
   */
  void update(const Pose& odometry);

  /**
   * @brief 读取推算的位姿。
   * @return 当前位姿。
   */
  Pose pose() const { return pose_; }

  /**
   * @brief 沿车头方向修正位置。
   * @param[in] reference_mm 参照物沿车头方向的位置，例如 X_wall − 传感器到车体中心的偏移，单位 mm。
   * @param[in] range_mm 测得的距离，单位 mm。
   * @note 小车的朝向与墙面垂直时，测得的距离直接给出沿行驶方向的位置。
   *       修正后小车沿车头方向的位置为 reference_mm − range_mm。
   */
  void correctAlongHeading(int32_t reference_mm, uint16_t range_mm);

 private:
  Pose pose_ = {0.0f, 0.0f, 0.0f};
  float offset_x_mm_ = 0.0f;
  float offset_y_mm_ = 0.0f;
};

// ---------------------------------------------------------------------------
// 距离对位
// ---------------------------------------------------------------------------
/**
 * @brief 距离对位控制器。
 * @details
 * 让小车停在与参照物距离为 d_target 的位置。
 * 输出速度 = 比例系数 × (d − d_target)，并限制在最低速度和最大速度之间；
 * 距离进入死区时输出 0。
 */
class ApproachController {
 public:
  /**
   * @brief 设置目标距离。
   * @param[in] target_mm 目标距离，单位 mm。
   */
  void setTarget(uint16_t target_mm) { target_mm_ = target_mm; }

  /**
   * @brief 计算一个控制周期的对位车速。
   * @param[in] range_mm 测得的距离，单位 mm。
   * @param[in] range_valid 距离读数是否有效。
   * @return 车速指令，单位 mm/s，正值为靠近参照物；距离无效时输出 0。
   */
  int16_t update(uint16_t range_mm, bool range_valid);

  /**
   * @brief 判断距离是否已经进入死区。
   * @return 在死区内时返回 true。
   */
  bool settled() const { return settled_; }

 private:
  uint16_t target_mm_ = 0;
  bool settled_ = false;
};
// ---------------------------------------------------------------------------
// 距离和相对角对位
// ---------------------------------------------------------------------------
/**
 * @brief 用两路超声波的距离和相对角进行对位。
 * @details
 * 让小车停在与参考面相距 d_target、车头与参考面垂直的位置。
 * 距离通道输出车速：v = kd × (d − d_target)，带最低速度和死区（复用 ApproachController）。
 * 角度通道输出角速度：ω = kθ × θ，带死区。相对角为正（右路比左路远）表示车头顺时针偏转，
 * 所以要逆时针转回去。
 * 相对角无效时不输出角速度，只做距离对位。
 */
class StereoAlignController {
 public:
  /**
   * @brief 设置对位的目标距离。
   * @param[in] target_mm 目标距离，单位 mm。
   */
  void setTarget(uint16_t target_mm) { approach_.setTarget(target_mm); }

  /**
   * @brief 计算一个控制周期的对位指令。
   * @param[in] angle_valid 相对角是否可以使用。
   * @param[in] distance_mm 两路的平均距离，单位 mm。
   * @param[in] distance_valid 距离读数是否有效。
   * @param[in] angle_deg10 相对角，单位 0.1°。
   * @param[out] v_mm_s 车速指令，单位 mm/s，正值为靠近参考面。
   * @param[out] omega_mrad_s 角速度指令，单位 mrad/s，逆时针为正。
   */
  void update(bool angle_valid, uint16_t distance_mm, bool distance_valid, int16_t angle_deg10,
              int16_t& v_mm_s, int16_t& omega_mrad_s);

  /**
   * @brief 判断是否已经对位完成。
   * @param[in] require_angle 为 true 时，相对角也必须在死区内才算完成。
   * @return 对位完成时返回 true。
   */
  bool settled(bool require_angle) const;

  /** @brief 相对角是否在死区内。 */
  bool angleSettled() const { return angle_settled_; }

 private:
  ApproachController approach_;  ///< 距离通道
  bool angle_settled_ = false;   ///< 相对角在死区内
};
