/**
 * @file config/robot_params.h
 * @brief 需要人工配置的整车参数：机构尺寸、车身尺寸、传感器安装和场地尺寸。
 * @details
 * 这里的数值描述小车的物理结构和比赛场地，改动后需要重新编译和下载。
 * 它们与运行中可以用串口命令调整的控制参数不同，所以单独放在这个文件里，
 * 不占用 RAM 和 EEPROM。
 *
 * 单位约定：长度用 mm，角度用 0.1°（DEG10），质量用 g。
 * 标有「待实测」的数值是估计值，量过实物之后要改。
 *
 * 坐标约定（小车）：原点在车体中心的地面投影上，x 轴指向车头，y 轴指向左侧，z 轴向上。
 * 坐标约定（场地）：原点在台面的一个角上，具体是哪个角等场地图纸确定后填写。
 */
#pragma once

#include <stdint.h>

/** @brief 把角度换算成 0.1°。参数是以度为准的常量表达式。 */
#define DEG10(deg) static_cast<int16_t>((deg) * 10.0f + 0.5f)

// ---------------------------------------------------------------------------
// 车身
// ---------------------------------------------------------------------------
namespace robot {

/** @brief 车身外形尺寸。 */
struct Body {
  static const int16_t kLengthMm = 300;  ///< 前后长度，待实测
  static const int16_t kWidthMm = 250;   ///< 左右宽度，待实测
  static const int16_t kHeightMm = 250;  ///< 不含工作臂时的高度，待实测
};

/** @brief 驱动轮。轮距和轮径在运行时也可以调整，见配置表的 wheel_base_mm、wheel_dia_mm。 */
struct Wheels {
  static const int16_t kDiameterMm = 65;       ///< 轮子直径，待实测
  static const int16_t kTrackMm = 200;        ///< 左右轮中心距，待实测
  /// @brief 编码器每圈计数（MG310 霍尔编码器：11 线 × 减速比 × 4 倍频）。
  ///        减速比按 1:30 估算为 1320，实测后同时修改配置表的 enc_cpr。
  static const int16_t kCountsPerRev = 1320;
};

// ---------------------------------------------------------------------------
// 工作臂
// ---------------------------------------------------------------------------
/** @brief 工作臂各段的长度，从回转中心开始依次测量。 */
struct Arm {
  static const int16_t kBoomLengthMm = 150;  ///< 大臂长度（大臂转轴到小臂转轴），待实测
  static const int16_t kForearmLengthMm = 120;  ///< 小臂长度（小臂转轴到铲斗转轴），待实测
  static const int16_t kBucketLengthMm = 100;   ///< 铲斗长度，待实测
  static const int16_t kBucketWidthMm = 120;    ///< 铲斗宽度，待实测
  static const int16_t kBucketDepthMm = 60;     ///< 铲斗深度，待实测
  /// @brief 大臂转轴离地的高度（工作臂在行驶姿态时），待实测
  static const int16_t kBoomPivotHeightMm = 60;
  /// @brief 大臂转轴到车体中心的距离，车头方向为正，待实测
  static const int16_t kBoomPivotOffsetMm = 20;
  /// @brief 铲斗在行驶姿态时最前端到车体中心的距离，防撞距离要按它计算
  static const int16_t kFrontOverhangMm = 180;
};

// ---------------------------------------------------------------------------
// 传感器的安装位置
// ---------------------------------------------------------------------------
/** @brief 两个前向超声波的安装位置。两个传感器左右对称、平行安装，都朝向车头。 */
struct RangeMount {
  static const int16_t kBaselineMm = 200;  ///< 两个传感器中心的距离（基线），待实测
  /// @brief 传感器到车体中心的前向距离，用来把测得的距离换算成车体中心的位置
  static const int16_t kForwardOffsetMm = 130;
  static const int16_t kHeightMm = 80;        ///< 安装高度，要避开 Dump Zone 的木框和铲斗
  static const int16_t kBeamHalfAngle = 150;  ///< 波束半宽，0.1°，约 7.5°
};

/** @brief MPU6050 的安装方向。固件约定：芯片的 x 轴指向车头，z 轴向上。 */
struct ImuMount {
  /// @brief 陀螺 z 轴与「逆时针为正的转向」是否同向。转向方向相反时改为 -1
  static const int8_t kYawSign = 1;
  /// @brief 陀螺 z 轴对应芯片的哪个轴：0 = x，1 = y，2 = z
  static const uint8_t kYawAxis = 2;
};

// ---------------------------------------------------------------------------
// 场地（2026 Warman 规则，具体坐标以附录图纸为准）
// ---------------------------------------------------------------------------
/** @brief 台面和平台。 */
struct Arena {
  static const int16_t kTableLengthMm = 2400;  ///< 台面长
  static const int16_t kTableWidthMm = 1200;   ///< 台面宽
  static const int16_t kTableHeightMm = 300;   ///< 台面上表面离地面的最小高度
  static const int16_t kPlatformWidthMm = 800;   ///< 平台宽
  static const int16_t kPlatformDepthMm = 595;   ///< 平台深
  static const int16_t kMidPlatformHeightMm = 245;  ///< 中层平台高
  static const int16_t kTopPlatformHeightMm = 145;  ///< 上层平台比中层高出的高度
  /// @brief 坡道的倾角，0.1°。坡道长 400 mm、宽 1200 mm，靠在中层平台上，待按图纸计算
  static const int16_t kRampAngleDeg10 = DEG10(31.5f);
};

/** @brief 比赛中的几个区域。位置是区域中心在场地坐标系中的坐标，待图纸确认。 */
struct Zones {
  // Start Zone 是一个 400 mm 的立方体，小车启动前要完整地放在里面
  static const int16_t kStartSizeMm = 400;        ///< Start Zone 的边长
  static const int16_t kStartXmm = 200;           ///< Start Zone 中心 x，待图纸确认
  static const int16_t kStartYmm = 200;           ///< Start Zone 中心 y，待图纸确认
  static const int16_t kStartHeadingDeg10 = 0;    ///< 启动时车头的朝向，待图纸确认

  // Dump Zone：400 mm × 400 mm，四周有约 30 mm 高的木框
  static const int16_t kDumpSizeMm = 400;         ///< Dump Zone 的边长
  static const int16_t kDumpBorderHeightMm = 30;  ///< 木框的高度
  static const int16_t kDumpXmm = 1000;           ///< Dump Zone 中心 x，待图纸确认
  static const int16_t kDumpYmm = 200;            ///< Dump Zone 中心 y，待图纸确认
  /// @brief 用超声波对位时面对的那面墙的位置，用来把测得的距离换算成车位，待图纸确认
  static const int16_t kDumpWallXmm = 1400;

  // Hopper：100 mm 的 PVC 管，长 298 mm，开口朝上
  static const int16_t kHopperOpeningMm = 100;    ///< 开口内径
  static const int16_t kHopperHeightMm = 298;     ///< 管长
  static const int16_t kHopperXmm = 1400;         ///< Hopper 中心 x，待图纸确认
  static const int16_t kHopperYmm = 1000;         ///< Hopper 中心 y，待图纸确认
  /// @brief Hopper 上缘离台面的高度，工作臂要举到这个高度以上才能卸货，待图纸确认
  static const int16_t kHopperRimHeightMm = 400;
  static const int16_t kHopperWallYmm = 1400;     ///< 对位时面对的那面墙的位置，待图纸确认

  // System End Zone：Dump Zone 属于它的一部分
  static const int16_t kEndSizeMm = 400;  ///< System End Zone 的边长
  static const int16_t kEndXmm = 200;     ///< System End Zone 中心 x，待图纸确认
  static const int16_t kEndYmm = 200;     ///< System End Zone 中心 y，待图纸确认
};

/** @brief 岩石：6 块 3D 打印的岩石，2 大 4 小，总质量 140 g。 */
struct Rocks {
  static const int16_t kCount = 6;           ///< 岩石数量
  static const int16_t kLargeCount = 2;      ///< 大岩石数量
  static const int16_t kSmallCount = 4;      ///< 小岩石数量
  static const int16_t kTotalMassG = 140;    ///< 总质量，g
};

}  // namespace robot
