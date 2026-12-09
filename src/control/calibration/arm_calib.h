/**
 * @file src/control/calibration/arm_calib.h
 * @brief 工作臂标定：关节脉宽—角度线性拟合和铲斗尖端正运动学。
 * @details
 * 舵机是位置舵机，内部会保持指令角，但固件没有角度回读。标定时由操作员把
 * 关节摆到 2～3 个位置，用角度尺测出物理角，再和当时的脉宽一起拟合：
 *
 *   角度 = slope · 脉宽 + intercept
 *
 * 拟合出的最小/最大标记角作为安全行程，对应脉宽作为标定端点。正运动学用
 * 连杆长度和关节角给出铲斗尖端的 (x, z)，只表示空载标称位置，不能作为触地
 * 或碰撞判断的依据。
 */
#pragma once

#include <stdint.h>

/** @brief 一个关节的脉宽—角度标记点。 */
struct ArmJointPoint {
  int16_t pulse_us;     ///< 当时的脉宽，µs
  int16_t angle_deg10;  ///< 角度尺测得的物理角，0.1°
};

/** @brief 一个关节的标定结果。 */
struct ArmJointFit {
  int16_t us_min;          ///< 最小标记角对应的脉宽，µs
  int16_t us_max;          ///< 最大标记角对应的脉宽，µs
  int16_t angle_min_deg10; ///< 安全行程下限，0.1°
  int16_t angle_max_deg10; ///< 安全行程上限，0.1°
  bool valid;              ///< 标记点足够且端点合法时为 true
};

/** @brief 铲斗尖端在车体侧视图中的位置。 */
struct ArmTip {
  float x_mm; ///< 相对车体中心的前伸量，mm
  float z_mm; ///< 离地高度，mm
};

/**
 * @brief 由关节标记点拟合脉宽—角度直线，并给出安全端点和脉宽端点。
 * @param[in] marks 标记点数组。
 * @param[in] count 标记点个数，至少 2 个。
 * @param[out] out 拟合结果。
 * @return 直线可解、端点落在 500～2500 µs 且最小/最大角度不同时返回 true。
 */
bool solveArmJoint(const ArmJointPoint* marks, uint8_t count, ArmJointFit& out);

/**
 * @brief 由关节指令角计算铲斗尖端位置（平面正运动学）。
 * @param[in] joint_deg10 四个关节的指令角，0.1°；使用前三个关节。
 * @param[in] boom_mm 大臂长度（大臂转轴到小臂转轴），mm。
 * @param[in] forearm_mm 小臂长度（小臂转轴到铲斗转轴），mm。
 * @param[in] bucket_mm 铲斗长度（铲斗转轴到斗齿/最低点），mm。
 * @param[in] pivot_x_mm 大臂转轴相对车体中心的前向位置，mm。
 * @param[in] pivot_z_mm 大臂转轴离地高度，mm。
 * @return 尖端的标称位置。
 * @note 角度约定：joint0 相对水平面，joint1 相对大臂，joint2 相对小臂；
 *       这是标称模型，负载、背隙和舵机误差都会让实际位置偏离。
 */
ArmTip bucketTipForward(const int16_t joint_deg10[4], float boom_mm, float forearm_mm, float bucket_mm,
                        float pivot_x_mm, float pivot_z_mm);