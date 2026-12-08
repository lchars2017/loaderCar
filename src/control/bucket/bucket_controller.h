/**
 * @file src/control/bucket/bucket_controller.h
 * @brief 料斗控制：4 个关节的限位、限速、同步插补和预设姿态。
 * @details
 * 舵机没有角度反馈。「到位」是指插补时间结束；角度指的是发给舵机的指令角度。
 * 铲取和卸货时小车行驶和工作臂动作的配合不在这里实现，由调度接口层完成。
 */
#pragma once

#include <stdint.h>

#include "hal/hal.h"

/** @brief 关节编号，顺序与 BucketPose 一致。 */
enum class JointId : uint8_t { Boom = 0, Arm, BucketPitch, BucketRotate, Count };

/** @brief 四个关节的角度，单位 0.1°，顺序与 JointId 一致。 */
typedef int16_t BucketPose[4];

/** @brief 预设姿态编号。 */
enum class PoseId : uint8_t {
  Travel = 0,  ///< 行驶
  ScoopReady,  ///< 铲取准备
  ScoopDown,   ///< 铲斗落地
  Lift,        ///< 举升
  Carry,       ///< 搬运
  DumpReady,   ///< 卸货准备
  Dump,        ///< 卸货
  Count
};

/** @brief 工作臂动作的执行状态。 */
enum class BucketStatus : uint8_t { Idle, Moving, Done, Failed };

/** @brief 工作臂控制：同步插补、限位和预设姿态。 */
class BucketController {
 public:
  /**
   * @brief 构造工作臂控制。
   * @param[in] servos 按关节编号排列的 4 个舵机指针，没有使用的关节可以为空指针。
   */
  BucketController(hal::PwmServo* const servos[4]);

  /**
   * @brief 上电初始化：舵机立即输出初始位（行驶姿态）对应的脉宽。
   */
  void begin();

  /**
   * @brief 四个关节同步运动到预设姿态。
   * @param[in] target 目标姿态。
   * @param[in] time_limit_ms 动作时限，单位 ms；0 表示使用配置表中的默认值。
   * @return 指令被接受时返回 true；正在运动时返回 false。
   */
  bool moveTo(PoseId target, uint16_t time_limit_ms);

  /**
   * @brief 运动到指定的关节角度。
   * @param[in] target 四个关节的目标角度，单位 0.1°；超出限位的角度被限制在限位内。
   * @param[in] time_limit_ms 动作时限，单位 ms；0 表示使用配置表中的默认值。
   * @return 指令被接受时返回 true；正在运动时返回 false。
   */
  bool moveToCustom(const BucketPose& target, uint16_t time_limit_ms);

  /**
   * @brief 停止运动，保持当前角度。
   */
  void hold();

  /**
   * @brief 推进一个控制周期，计算插补角度并写舵机。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void update(uint32_t now_ms);

  /**
   * @brief 判断是否空闲。
   * @return 没有正在执行的动作时返回 true。
   */
  bool isIdle() const { return status_ == BucketStatus::Idle; }

  /**
   * @brief 读取动作状态。
   * @return 当前状态。
   */
  BucketStatus status() const { return status_; }

  /**
   * @brief 读取当前的指令角度。
   * @param[out] out 四个关节的角度，单位 0.1°。
   */
  void joints(BucketPose& out) const;

  /**
   * @brief 判断当前角度是否在预设姿态附近。
   * @param[in] pose 预设姿态。
   * @param[in] tol_deg10 容差，单位 0.1°。
   * @return 四个关节都在容差内时返回 true。
   */
  bool atPose(PoseId pose, int16_t tol_deg10) const;

  /**
   * @brief 读取预设姿态的关节角度。
   * @param[in] pose 预设姿态编号。
   * @param[out] out 四个关节的角度，单位 0.1°，已经过限位检查。
   */
  static void poseAngles(PoseId pose, BucketPose& out);

  /**
   * @brief 把角度限制在关节的软件限位范围内。
   * @param[in] joint 关节编号。
   * @param[in] angle_deg10 角度，单位 0.1°。
   * @return 限制后的角度，单位 0.1°。
   */
  static int16_t clampAngle(uint8_t joint, int16_t angle_deg10);

 private:
  /**
   * @brief 接受一个新的目标角度并开始插补。
   * @param[in] target 四个关节的目标角度，单位 0.1°。
   * @param[in] time_limit_ms 动作时限，单位 ms；0 表示使用默认值。
   * @return 指令被接受时返回 true；正在运动时返回 false。
   */
  bool start(const BucketPose& target, uint16_t time_limit_ms);

  hal::PwmServo* servos_[4];
  BucketStatus status_ = BucketStatus::Idle;
  BucketPose start_ = {0, 0, 0, 0};   ///< 运动起点的角度
  BucketPose target_ = {0, 0, 0, 0};  ///< 运动终点的角度
  BucketPose current_ = {0, 0, 0, 0}; ///< 当前发给舵机的角度
  uint32_t duration_ms_ = 0;          ///< 整个动作的时间，四个关节同时结束
  uint32_t start_ms_ = 0;
  uint32_t limit_ms_ = 0;
  bool armed_ = false; ///< 已经接受指令，等待第一次 update()
};

/**
 * @brief 把关节角度换算成舵机脉宽。
 * @param[in] joint 关节编号。
 * @param[in] angle_deg10 角度，单位 0.1°。
 * @return 脉宽，单位 µs，限制在 500～2500 之内。
 * @note 供测试和调试使用；换算使用配置表中的关节限位和脉宽标定值。
 */
uint16_t bucketAngleToUs(uint8_t joint, int16_t angle_deg10);