/**
 * @file src/config/calib_table.h
 * @brief 标定块清单：单机安装偏差和机构映射，全部可以运行时修改并保存。
 * @details
 *   X(名称, 默认值, 最小值, 最大值)
 *
 * 与配置表（config_table.h）分开保存：配置表放控制增益和运行策略，标定块放
 * 「这台车实际装成什么样」。标定块使用独立的 EEPROM A/B 双槽和版本号，升级
 * CONFIG_VERSION 不会把它冲掉。
 *
 * 约定：
 *   * 数值一律按 int16_t 保存。
 *   * 只允许在清单末尾追加字段；重排或删除字段必须升 CAL_VERSION 并写迁移。
 *   * 未标定的类别由 cal::valid() 判断，模块在无效时回退到 robot_params.h
 *     或配置表中的原值。
 */
#pragma once

#include <stdint.h>

#include "config/config_table.h"  // 舵机脉宽默认值、关节和姿态编号

#define CAL_VERSION 1

// ---------------------------------------------------------------------------
// 标定项清单
// ---------------------------------------------------------------------------
#define CAL_TABLE(X)                                                          \
  /* ---- 两路超声波：安装位置和个体差异 ---- */                              \
  X(range_l_fwd_mm, robot::RangeMount::kForwardOffsetMm, -500, 1000)          \
  X(range_r_fwd_mm, robot::RangeMount::kForwardOffsetMm, -500, 1000)          \
  X(range_l_lat_mm, (robot::RangeMount::kBaselineMm / 2), -500, 500)          \
  X(range_r_lat_mm, -(robot::RangeMount::kBaselineMm / 2), -500, 500)         \
  X(range_l_yaw_deg10, 0, -450, 450)                                          \
  X(range_r_yaw_deg10, 0, -450, 450)                                          \
  X(range_l_scale_pm, 1000, 800, 1200)                                        \
  X(range_r_scale_pm, 1000, 800, 1200)                                        \
                                                                              \
  /* ---- MPU6050：水平安装零位和陀螺刻度 ---- */                            \
  X(imu_pitch_zero_deg10, 0, -900, 900)                                       \
  X(imu_roll_zero_deg10, 0, -900, 900)                                        \
  X(imu_gyro_bias_mrad_s, 0, -500, 500)                                      \
  X(imu_gyro_scale_pm, 1000, 800, 1200)                                       \
                                                                              \
  /* ---- 工作臂：每个关节的脉宽端点和物理角端点 ---- */                     \
  CAL_JOINT(X, 0, SERVO_PULSE_MIN_US_0, SERVO_PULSE_MAX_US_0, 0, 1800)        \
  CAL_JOINT(X, 1, SERVO_PULSE_MIN_US_1, SERVO_PULSE_MAX_US_1, 0, 1800)        \
  CAL_JOINT(X, 2, SERVO_PULSE_MIN_US_2, SERVO_PULSE_MAX_US_2, 0, 1800)        \
  CAL_JOINT(X, 3, SERVO_PULSE_MIN_US_3, SERVO_PULSE_MAX_US_3, 0, 1800)        \
                                                                              \
  /* ---- 工作臂：连杆尺寸和转轴位置 ---- */                                  \
  X(arm_boom_mm, robot::Arm::kBoomLengthMm, 20, 600)                          \
  X(arm_forearm_mm, robot::Arm::kForearmLengthMm, 20, 600)                    \
  X(arm_bucket_mm, robot::Arm::kBucketLengthMm, 20, 400)                      \
  X(arm_pivot_x_mm, robot::Arm::kBoomPivotOffsetMm, -300, 300)                \
  X(arm_pivot_z_mm, robot::Arm::kBoomPivotHeightMm, 0, 500)                   \
  X(arm_bucket_tip_mm, robot::Arm::kFrontOverhangMm, 0, 600)                  \
  X(arm_scoop_forward_mm, 120, 0, 1000)                                       \
                                                                              \
  /* ---- 工作臂：预设姿态（编号见 PoseId） ---- */                           \
  CAL_POSE(X, 0, 0, 0, 0, 0)                   /* 行驶 */                     \
  CAL_POSE(X, 1, 900, 900, 900, 0)             /* 铲取准备 */                 \
  CAL_POSE(X, 2, 300, 1200, 1500, 0)           /* 铲斗落地 */                 \
  CAL_POSE(X, 3, 1500, 600, 600, 0)            /* 举升 */                     \
  CAL_POSE(X, 4, 1200, 800, 900, 0)            /* 搬运 */                     \
  CAL_POSE(X, 5, 1600, 900, 900, 0)            /* 卸货准备 */                 \
  CAL_POSE(X, 6, 1600, 900, 1700, 900)         /* 卸货 */                     \
                                                                              \
  /* ---- 底盘：左右轮每计数距离的比例修正 ---- */                            \
  X(wheel_l_scale_pm, 1000, 800, 1200)                                        \
  X(wheel_r_scale_pm, 1000, 800, 1200)

/** @brief 生成一个关节的 4 个标定项：脉宽下限/上限、物理角下限/上限。 */
#define CAL_JOINT(X, j, us_lo, us_hi, angle_lo, angle_hi) \
  X(arm_j##j##_us_min, us_lo, 500, 2500)                  \
  X(arm_j##j##_us_max, us_hi, 500, 2500)                  \
  X(arm_j##j##_angle_min_deg10, angle_lo, -1800, 1800)    \
  X(arm_j##j##_angle_max_deg10, angle_hi, -1800, 1800)

/** @brief 生成一个预设姿态的 4 个关节角度标定项。 */
#define CAL_POSE(X, p, a, b, c, d)      \
  X(pose##p##_j0_deg10, a, -1800, 1800) \
  X(pose##p##_j1_deg10, b, -1800, 1800) \
  X(pose##p##_j2_deg10, c, -1800, 1800) \
  X(pose##p##_j3_deg10, d, -1800, 1800)
