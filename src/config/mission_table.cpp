/**
 * @file src/config/mission_table.cpp
 * @brief 轨迹段表和动作序列表的具体数据。
 */
#include "config/mission_table.h"

namespace cfg {

// 预设姿态的编号与 control/bucket/bucket_controller.h 中的 PoseId 一致：
// 0 行驶、1 铲取准备、2 铲斗落地、3 举升、4 搬运、5 卸货准备、6 卸货

// 占位值：从 Start Zone 直行 1 m 到 Dump Zone。场地确定后修改。
const TrajSeg kTrajAtoB[] = {
    {SegKind::Straight, 1000, 0, Id::max_speed_mm_s, Id::Count},
};
const uint8_t kTrajAtoBCount = 1;

// 占位值：先后退离开 Dump Zone 的边框，原地左转 90°，再直行 1 m 到 Hopper。场地确定后修改。
const TrajSeg kTrajBtoC[] = {
    {SegKind::Straight, -500, 0, Id::max_speed_mm_s, Id::Count},
    {SegKind::Turn, 900, 0, Id::max_turn_rate_deg_s, Id::Count},
    {SegKind::Straight, 1000, 0, Id::max_speed_mm_s, Id::Count},
};
const uint8_t kTrajBtoCCount = 3;

// 占位值：沿原路后退返回，再去收集下一批岩石。场地确定后修改。
const TrajSeg kTrajCToB[] = {
    {SegKind::Straight, -1000, 0, Id::max_speed_mm_s, Id::Count},
    {SegKind::Turn, -900, 0, Id::max_turn_rate_deg_s, Id::Count},
    {SegKind::Straight, 150, 0, Id::max_speed_mm_s, Id::Count},
};
const uint8_t kTrajCToBCount = 3;

// 占位值：退回 Dump Zone。规则 R28 规定 Dump Zone 属于 System End Zone。场地确定后修改。
const TrajSeg kTrajToHome[] = {
    {SegKind::Straight, -1000, 0, Id::max_speed_mm_s, Id::Count},
    {SegKind::Turn, -900, 0, Id::max_turn_rate_deg_s, Id::Count},
};
const uint8_t kTrajToHomeCount = 2;

// 铲取：铲取准备 → 铲斗落地 → 低速前进切入货物（顶住障碍时提前结束）→ 举升 → 搬运姿态
// 前进距离是占位值：对位时传感器离墙 200 mm，前进 120 mm 后还有 80 mm，大于对位状态下的停车距离
const SeqStep kSeqScoop[] = {
    {SeqStepKind::BucketPose, 0, 1, 0, Id::Count},
    {SeqStepKind::BucketPose, 0, 2, 0, Id::Count},
    {SeqStepKind::Drive, kStepUntilStuck | kStepUseCalScoop, 0, 120, Id::scoop_speed_mm_s},
    {SeqStepKind::BucketPose, 0, 3, 0, Id::Count},
    {SeqStepKind::BucketPose, 0, 4, 0, Id::Count},
};
const uint8_t kSeqScoopCount = 5;

// 卸货：举升 → 卸货准备 → 翻转卸货 → 回到行驶姿态
const SeqStep kSeqDump[] = {
    {SeqStepKind::BucketPose, 0, 3, 0, Id::Count},
    {SeqStepKind::BucketPose, 0, 5, 0, Id::Count},
    {SeqStepKind::BucketPose, 0, 6, 0, Id::Count},
    {SeqStepKind::BucketPose, 0, 0, 0, Id::Count},
};
const uint8_t kSeqDumpCount = 4;

}  // namespace cfg
