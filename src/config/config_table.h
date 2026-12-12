/**
 * @file src/config/config_table.h
 * @brief 配置表清单：全部可以在运行时修改的参数都在这一份清单中。
 * @details
 *   X(名称, 默认值, 最小值, 最大值)
 *
 * 新增参数只需要在清单中加一行。枚举、参数描述表、EEPROM 中保存的数据结构
 * 都由这份清单生成（见 config.h / config.cpp）。注意：
 *   * 数值一律按 int16_t 保存，取值必须在 -32768～32767 之间。
 *   * 清单中参数的顺序或数量变化后，CONFIG_VERSION 加 1。
 *   * 标有「标定」「待硬件确认」的默认值只是让程序能够运行的占位值，实测后修改。
 *
 * 硬件 IO 是编译期常量，不占用 RAM 和 EEPROM，见本文件后半部分。
 */
#pragma once

#include <stdint.h>

#include "robot_params.h"  // 整车和场地的尺寸（config/robot_params.h）

#define CONFIG_VERSION 3
#define FW_VERSION "0.1.0"

// ---------------------------------------------------------------------------
// 参数清单
// ---------------------------------------------------------------------------
#define CONFIG_TABLE(X)                                             \
  /* ---- 运动控制 ---- */                                          \
  X(wheel_base_mm, 200, 50, 500)               /* 轮距，标定 */         \
  X(wheel_dia_mm, 65, 10, 200)                 /* 轮子直径 */           \
  X(enc_cpr, 1320, 1, 32767)                   /* 编码器每圈计数 */     \
  X(max_speed_mm_s, 300, 20, 1000)             /* 最大车速 */           \
  X(accel_mm_s2, 200, 10, 2000)                /* 加速度 */             \
  X(decel_mm_s2, 300, 10, 2000)                /* 减速度 */             \
  X(max_turn_rate_deg_s, 120, 10, 360)         /* 最大转向角速度 */     \
  X(turn_accel_deg_s2, 360, 10, 3600)          /* 转向角加速度 */       \
  X(turn_decel_deg_s2, 360, 10, 3600)          /* 转向角减速度 */       \
  X(motor_l_deadband, 80, 0, 1000)             /* 左电机最小有效输出（千分比），标定 */ \
  X(motor_r_deadband, 80, 0, 1000)             /* 右电机最小有效输出（千分比），标定 */ \
  X(motor_l_gain, 1000, 100, 2000)             /* 左电机增益（满速时的千分比），标定 */ \
  X(motor_r_gain, 1000, 100, 2000)             /* 右电机增益（千分比），标定 */ \
  X(move_timeout_margin_ms, 1500, 0, 10000)    /* 行驶超时 = 2 倍理论时间 + 此值 */ \
  X(dist_tol_mm, 2, 0, 50)                     /* 行驶到位的距离容差 */ \
  X(turn_tol_deg10, 5, 1, 100)                 /* 转向到位的角度容差（0.1°） */ \
                                                                     \
  /* ---- 工作臂：关节参数，编号见 control/bucket/bucket_controller.h ---- */ \
  CFG_JOINT(X, 0, 0, 1800, 60, 0)              /* 大臂，行程待硬件确认 */ \
  CFG_JOINT(X, 1, 0, 1800, 60, 60)             /* 小臂 */               \
  CFG_JOINT(X, 2, 0, 1800, 60, 120)            /* 铲斗上下 */           \
  CFG_JOINT(X, 3, 0, 1800, 60, 180)            /* 铲斗旋转 */           \
                                                                     \
  /* ---- 工作臂：预设姿态，编号见 PoseId，数值待整定 ---- */         \
  CFG_POSE(X, 0, 0, 0, 0, 0)                   /* 行驶 */               \
  CFG_POSE(X, 1, 900, 900, 900, 0)             /* 铲取准备 */           \
  CFG_POSE(X, 2, 300, 1200, 1500, 0)           /* 铲斗落地 */           \
  CFG_POSE(X, 3, 1500, 600, 600, 0)            /* 举升 */               \
  CFG_POSE(X, 4, 1200, 800, 900, 0)            /* 搬运 */               \
  CFG_POSE(X, 5, 1600, 900, 900, 0)            /* 卸货准备 */           \
  CFG_POSE(X, 6, 1600, 900, 1700, 900)         /* 卸货 */               \
                                                                     \
  /* ---- 传感器 ---- */                                            \
  X(range_period_ms, 60, 60, 1000)             /* 测距周期 */           \
  X(range_min_mm, 20, 0, 1000)                 /* 最小有效距离 */       \
  X(range_max_mm, 4000, 100, 9999)             /* 最大有效距离 */       \
  X(range_median_n, 5, 3, 5)                   /* 中值滤波窗口长度 */   \
  X(range_lpf_alpha_pm, 300, 10, 1000)         /* 低通滤波系数（千分比） */ \
  X(range_noecho_limit, 10, 0, 100)             /* 连续无回波次数上限，0 表示不判断 */ \
  X(range_stale_periods, 3, 1, 20)             /* 多少个周期没有有效样本算数据过期 */ \
  X(range_baseline_mm, robot::RangeMount::kBaselineMm, 20, 1000)  /* 两路超声波的基线，标定 */ \
  X(range_pair_max_diff_mm, 300, 10, 2000)   /* 两路距离差的上限，超过时不使用相对角 */ \
  X(range_pair_max_angle_deg10, 100, 10, 150) /* 相对角的有效上限，超过时只做单路对位 */ \
  X(range_sensor_offset_mm, robot::RangeMount::kForwardOffsetMm, 0, 1000) /* 传感器到车体中心的前向距离 */ \
  X(approach_kp_milli, 50, 1, 1000)            /* 对位比例系数 ×1000，整定 */ \
  X(approach_vmin_mm_s, 60, 10, 200)           /* 对位最低速度 */       \
  X(approach_vmax_mm_s, 150, 20, 500)          /* 对位最高速度 */       \
  X(approach_deadband_mm, 10, 1, 100)          /* 对位死区 */           \
  X(jump_threshold_mm, 30, 5, 500)             /* 跳变阈值 */           \
  X(wall_hysteresis_mm, 15, 1, 200)            /* 到达墙面的回差 */     \
  X(stuck_samples, 5, 2, 50)                   /* 顶住判定样本数 */     \
  X(align_angle_kp_1_s, 2, 1, 20)           /* 角度对位的比例系数：ω = kp × 相对角，单位 1/s，整定 */ \
  X(align_angle_deadband_deg10, 30, 5, 200)  /* 角度对位的死区（0.1°） */ \
  X(target_range_b_mm, 200, 20, 9999)          /* 取货位目标距离，待硬件确认 */ \
  X(target_range_c_mm, 200, 20, 9999)          /* 卸货位目标距离，待硬件确认 */ \
                                                                     \
  /* ---- 任务 ---- */                                              \
  X(tmo_init_ms, 2000, 100, 10000)             /* 各状态的超时时间 */   \
  X(tmo_selfcheck_ms, 1000, 100, 10000)                                \
  X(tmo_goto_b_ms, 15000, 500, 30000)                                  \
  X(tmo_align_b_ms, 5000, 500, 30000)                                  \
  X(tmo_scoop_ms, 20000, 500, 30000)                                    \
  X(tmo_goto_c_ms, 15000, 500, 30000)                                  \
  X(tmo_align_c_ms, 5000, 500, 30000)                                  \
  X(tmo_dump_ms, 20000, 500, 30000)                                     \
  X(tmo_return_ms, 20000, 500, 30000)   /* 返回 End Zone 的超时 */ \
  X(seq_step_timeout_ms, 10000, 100, 30000)      /* 动作序列每一步的超时 */ \
  X(slow_distance_mm, 400, 50, 9999)            /* 小于此距离开始减速 */ \
  X(stop_distance_mm, 80, 20, 9999)            /* 小于此距离紧急停车 */ \
  X(align_stop_distance_mm, 40, 10, 9999)       /* 对位状态下的停车距离 */ \
  X(scoop_speed_mm_s, 80, 10, 300)              /* 铲取时的低速，也是「高速行驶」的界限 */ \
  X(bucket_move_timeout_ms, 8000, 100, 30000)   /* 工作臂动作的默认时限 */ \
  X(manual_timeout_ms, 500, 100, 5000)          /* 手动指令超时 */       \
  X(external_control_enabled, 0, 0, 1)          /* 是否允许外部控制 */ \
  X(mission_batches, 2, 1, 6)                   /* 计划的批次（收集 → 投放往返）数 */ \
  X(mission_budget_100ms, 950, 50, 1100)        /* 时间预算，单位 100 ms；超过后不再开始新的一批 */ \
  X(mission_limit_100ms, 1100, 100, 1200)       /* 任务总时间的硬限，单位 100 ms；超过后停机 */ \
  X(batch_time_100ms, 250, 50, 1000)            /* 一批（收集 → 投放）的估计时间，单位 100 ms */ \
  /* ---- MPU6050 姿态传感器 ---- */ \
  X(imu_gyro_bias_z_mrad_s, 0, -500, 500)     /* 陀螺 z 轴零偏（mrad/s），上电校准后可以用 save 保存 */ \
  X(imu_heading_trust_pm, 20, 0, 500)         /* 航向融合中编码器差速航向的修正力度（千分比每秒） */ \
  X(ramp_pitch_deg10, 80, 10, 300)            /* 俯仰角超过它就认为在坡道上（0.1°） */

// 每个关节 4 个参数：最小角度、最大角度、最大角速度、启动延时。
#define CFG_JOINT(X, j, lo, hi, rate, delay)                    \
  X(joint##j##_min_deg10, lo, -1800, 1800)                      \
  X(joint##j##_max_deg10, hi, -1800, 1800)                      \
  X(joint##j##_max_rate_deg_s, rate, 5, 360)                    \
  X(joint##j##_start_delay_ms, delay, 0, 1000)

// 每个预设姿态 4 个关节的角度（0.1°）。
#define CFG_POSE(X, p, a, b, c, d)                               \
  X(pose##p##_j0_deg10, a, -1800, 1800)                          \
  X(pose##p##_j1_deg10, b, -1800, 1800)                          \
  X(pose##p##_j2_deg10, c, -1800, 1800)                          \
  X(pose##p##_j3_deg10, d, -1800, 1800)

// ---------------------------------------------------------------------------
// 硬件 IO：编译期常量，修改后需要重新编译和下载。
// 当前按 CLAUDE.md 的「四轮 TB6612 驱动方案（定稿）」填写，与 docs/hardware.md 同步。
//
// 行走电机：一块 TB6612 四路驱动模块（板上两片 TB6612FNG），每路只带 1 个电机
// ---------------------------------------------------------------------------
// 实物接线（2026-12-12 用 wheel 命令逐路实测，以实际轮位为准）：
//   Motor A（J4）= 右后轮，Motor B（J4）= 右前轮，
//   Motor C（J6）= 左前轮，Motor D（J6）= 左后轮。
// 下面的 PIN_MOTOR_xx 按实际轮位命名。每路 3 根控制线：PWM 调速，IN1、IN2 控制方向；
// STBY 是整块模块的使能，高电平工作、低电平待机。
//
// PWM 端占 D5（Timer3）和 D6～D8（Timer4），避开 Timer0（millis）和 Timer5（Servo 库），
// 也不碰 Servo 库占用的 D44～D46。方向端用 D26～D33：这组引脚没有中断功能，
// 做普通数字输出正合适，把有中断的引脚留给编码器和超声波。STBY 接 D34。
//
// INVERT 为 1 表示该轮接线方向与「前进」相反，输出取反。四个轮子各自独立配置，
// 上车后发现某个轮子转反了，只改它自己这一项，不用拆线。

// Motor C（J6）：左前轮
#define PIN_MOTOR_LF_PWM 7   // Timer4 PWM（OC4B）
#define PIN_MOTOR_LF_IN1 30  // CIN1
#define PIN_MOTOR_LF_IN2 31  // CIN2
#define MOTOR_LF_INVERT 0

// Motor B（J4）：右前轮
#define PIN_MOTOR_RF_PWM 6   // Timer4 PWM（OC4A）
#define PIN_MOTOR_RF_IN1 28  // BIN1
#define PIN_MOTOR_RF_IN2 29  // BIN2
#define MOTOR_RF_INVERT 0

// Motor D（J6）：左后轮。实测正向输出时轮子反转，故取反。
#define PIN_MOTOR_LR_PWM 8   // Timer4 PWM（OC4C）
#define PIN_MOTOR_LR_IN1 32  // DIN1
#define PIN_MOTOR_LR_IN2 33  // DIN2
#define MOTOR_LR_INVERT 1

// Motor A（J4）：右后轮。实测正向输出时轮子反转，故取反。
#define PIN_MOTOR_RR_PWM 5   // Timer3 PWM（OC3A）
#define PIN_MOTOR_RR_IN1 26  // AIN1
#define PIN_MOTOR_RR_IN2 27  // AIN2
#define MOTOR_RR_INVERT 1

// 整块模块的 STBY 使能（板内已把两片 TB6612 的 STBY 并在一起，从 J4 引出）。
// TB6612 没有 L298N 的 ENA/ENB 跳线帽：PWM 引脚直接接主控，任何占空比都能调速；
// STBY 为高时通道工作，为低时整块模块待机、电机自由滑行。上电时由驱动把它拉高。
#define PIN_MOTOR_STBY 34

// 舵机信号线：大臂、小臂、铲斗上下、铲斗旋转
#define PIN_SERVO_BOOM 22
#define PIN_SERVO_ARM 23
#define PIN_SERVO_BUCKET 24
#define PIN_SERVO_ROTATE 25
// 舵机的有效脉宽范围（µs），对应关节的最小角度和最大角度。
// DS3218MG 的标称范围是 500～2500 µs，实物行程待硬件确认。
// 如果某个舵机安装方向相反，把两个数值对调即可。
#define SERVO_PULSE_MIN_US_0 500
#define SERVO_PULSE_MAX_US_0 2500
#define SERVO_PULSE_MIN_US_1 500
#define SERVO_PULSE_MAX_US_1 2500
#define SERVO_PULSE_MIN_US_2 500
#define SERVO_PULSE_MAX_US_2 2500
#define SERVO_PULSE_MIN_US_3 500
#define SERVO_PULSE_MAX_US_3 2500

// 行走电机编码器 A 相、B 相。只接左前、右前两个编码器就能满足行驶。
//
// !!! 注意：ATmega2560 上只有下面这些引脚有中断功能：
//     * 引脚变化中断：D10～D13、D50～D53；D14、D15；A8～A15
//     * 外部中断：D2、D3、D18、D19（D20、D21 已用于 MPU6050）
//   D26～D37 和 A0～A7 都没有中断功能，编码器和超声波的 Echo 不能接在它们上面。
// 下面按 A10～A13（引脚变化中断，A 相、B 相都接）填写；A8、A9 留给两路超声波的 Echo。
// 实物接线：左前轮是 Motor C，它的 E3A/E3B 接 A10/A11；右前轮是 Motor B，E2A/E2B 接 A12/A13。
// 另一种接法是只接 A 相到 D2、D3、D18、D19（外部中断），B 相可以接任意数字引脚。
#define PIN_ENC_LF_A A10
#define PIN_ENC_LF_B A11
#define PIN_ENC_RF_A A12
#define PIN_ENC_RF_B A13
#define ENC_LF_INVERT 0
#define ENC_RF_INVERT 0

// 编码器是否已经接线。
//   0 = 没接（电机带编码器，但线还没接上）→ 里程计改用「按指令速度推算」（TimeOdometry）。
//   1 = 已接 → 用编码器计数推算（EncoderOdometry）。
// 注意：编码器没接却设成 1 时，计数永远是 0，位姿不会前进，`move straight` 之类的
// 按距离行驶会因为「走不到位」一直等到超时。接好线之后再把这里改成 1。
#define ENC_INSTALLED 0

// 两路前向超声波（HC-SR04 类）：#1 在左前，#2 在右前，安装位置见 robot::RangeMount。
// Echo 必须接有引脚变化中断或外部中断的引脚（A8、A9 属于 PCINT2 组）。
#define PIN_RANGE_TRIG A0    // 超声波 #1（左前）Trig
#define PIN_RANGE_ECHO A8    // 超声波 #1（左前）Echo
#define PIN_RANGE2_TRIG A1   // 超声波 #2（右前）Trig
#define PIN_RANGE2_ECHO A9   // 超声波 #2（右前）Echo

// MPU 六轴姿态传感器，I2C 接口。AD0 接地时地址是 0x68，AD0 接 VCC 时是 0x69。
// 实物实测：0x68 有应答（WHO_AM_I=0x70，是 MPU-6500），0x69 无应答。
#define PIN_IMU_SDA 20       // D20
#define PIN_IMU_SCL 21       // D21
#define IMU_I2C_ADDR 0x68

// 调试串口：D0、D1，不能另作他用
#define DEBUG_BAUD 115200

// 状态灯：板载 LED
#define PIN_LED 13

// 启动信号。待硬件确认（H-03）：< 0 表示没有启动输入，只能用串口命令启动。
#define PIN_START_SIGNAL -1

// 启动模式跳线。上电时读取一次，决定进入调试模式还是运行模式：
//   低电平（用跳线帽把该引脚短接到 GND）= 运行模式：自检完成后自动开始比赛流程，串口不能控制。
//   悬空（开启内部上拉，读到高电平）          = 调试模式：上电后等待串口命令（默认）。
// 用内部上拉、跳线短地，跳线掉落或接触不良只会落到调试模式，车不会自己动。
// 与「启动信号」不是同一个引脚：模式跳线是赛前设置，启动信号是比赛时的单个启动动作。
#define PIN_BOOT_MODE 4

// 电池电压检测。待硬件确认（H-09）：< 0 表示没有电压检测，不实现低电压保护。
#define PIN_BATTERY_SENSE -1

// 看门狗。待硬件确认（H-11）：旧版 Mega 2560 的引导程序在复位后不会关闭看门狗，
// 看门狗复位后会反复重启。确认板子的引导程序支持看门狗复位（例如 Optiboot）之前，
// 把这个值改为 0。
#define WATCHDOG_ENABLE 1
