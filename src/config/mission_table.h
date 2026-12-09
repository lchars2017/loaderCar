/**
 * @file src/config/mission_table.h
 * @brief 任务参数表：轨迹段表和动作序列。
 * @details
 * 这两张表是二维数据，不能放进 CONFIG_TABLE 清单，所以单独定义。
 * 表中引用的速度、距离等数值按名称引用配置表中的参数，整定时用串口命令修改，
 * 不需要改这里。
 *
 * @warning 表中的距离、角度是占位值。场地确定后按实测修改（待硬件确认 H-05）。
 */
#pragma once

#include <stdint.h>

#include "config/config.h"

namespace cfg {

// ---------------------------------------------------------------------------
// 轨迹段表
// ---------------------------------------------------------------------------
/** @brief 轨迹段的类型。 */
enum class SegKind : uint8_t {
  Straight, ///< 直线行驶
  Turn,     ///< 原地转向
  Arc,      ///< 弧线行驶
  ToRange,  ///< 直线行驶，直到测距达到目标值（用地标检测「到达墙面」）
};

/**
 * @brief 一段轨迹。
 * @details
 *   Straight：a 是距离 mm（负数表示后退）
 *   Turn：     a 是角度 0.1°（正数左转）
 *   Arc：      a 是角度 0.1°，b 是半径 mm
 *   ToRange：  结束条件是测距不大于 end_range 这一项的数值
 */
struct TrajSeg {
  SegKind kind;  ///< 轨迹段类型
  int32_t a;     ///< 距离、角度或半径，含义由 kind 决定
  int32_t b;     ///< 弧线的半径，单位 mm；其他类型不使用
  Id speed;      ///< 车速（mm/s）或转向角速度（°/s）的配置项
  Id end_range;  ///< ToRange 段的目标距离；其他段为 Id::Count
};

/** @brief 从 A 点到 B 点的轨迹段表。 */
extern const TrajSeg kTrajAtoB[];
/** @brief 从 A 点到 B 点的轨迹段数。 */
extern const uint8_t kTrajAtoBCount;

/** @brief 从 B 点到 C 点的轨迹段表。 */
extern const TrajSeg kTrajBtoC[];
/** @brief 从 B 点到 C 点的轨迹段数。 */
extern const uint8_t kTrajBtoCCount;
// 从 Hopper 返回 Dump Zone，去收集下一批岩石
extern const TrajSeg kTrajCToB[];
extern const uint8_t kTrajCToBCount;
// 返回 System End Zone（Dump Zone 属于 End Zone 的一部分）
extern const TrajSeg kTrajToHome[];
extern const uint8_t kTrajToHomeCount;

// ---------------------------------------------------------------------------
// 动作序列
// ---------------------------------------------------------------------------
/** @brief 动作序列中一步的类型。 */
enum class SeqStepKind : uint8_t {
  BucketPose, ///< 工作臂转到预设姿态，到位后进入下一步
  Drive,      ///< 直线行驶 dist mm，行驶完成后进入下一步
  Wait,       ///< 等待 dist ms
};

/** @brief Drive 步的标志位：顶住障碍时提前结束。 */
const uint8_t kStepUntilStuck = 0x01;

/** @brief Drive 步的标志位：距离改用标定块中的铲取前进距离。 */
const uint8_t kStepUseCalScoop = 0x02;

/** @brief 动作序列中的一步。 */
struct SeqStep {
  SeqStepKind kind; ///< 步骤类型
  uint8_t flags;    ///< 标志位，例如 kStepUntilStuck
  int16_t pose;     ///< BucketPose 步：PoseId
  int32_t dist;     ///< Drive 步的距离 mm（负数表示后退）；Wait 步的时间 ms
  Id speed;         ///< Drive 步的车速配置项
};

/** @brief 铲取动作序列。 */
extern const SeqStep kSeqScoop[];
/** @brief 铲取动作序列的步数。 */
extern const uint8_t kSeqScoopCount;

/** @brief 卸货动作序列。 */
extern const SeqStep kSeqDump[];
/** @brief 卸货动作序列的步数。 */
extern const uint8_t kSeqDumpCount;

}  // namespace cfg