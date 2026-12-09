/**
 * @file src/config/calib.h
 * @brief 标定块的存取接口：单机安装偏差、机构映射和有效类别掩码。
 * @details
 *   cal::get(cal::Id::range_l_fwd_mm)      运行时读取
 *   cal::set(cal::Id::range_l_fwd_mm, 130) 修改，超出范围时返回 false
 *   cal::valid(cal::Category::RangeForward) 该类标定是否有效
 *   cal::load() / cal::save()               从 EEPROM 的 A/B 双槽读取/保存
 *
 * 标定值使用独立的 EEPROM 区域和 CAL_VERSION，升级配置表不会冲掉现场标定。
 * 未标定的类别由 valid() 返回 false，模块应回退到 robot_params.h 或配置表的原值。
 */
#pragma once

#include <stdint.h>

#include "config/calib_table.h"

namespace cal {

/** @brief 标定项编号，由 CAL_TABLE 清单生成。 */
enum class Id : uint8_t {
#define CAL_ENUM(name, def, lo, hi) name,
  CAL_TABLE(CAL_ENUM)
#undef CAL_ENUM
      Count
};

/** @brief 标定项个数。 */
constexpr uint8_t kCount = static_cast<uint8_t>(Id::Count);

/** @brief 一个标定项的取值范围。 */
struct ParamInfo {
  int16_t def; ///< 默认值
  int16_t lo;  ///< 最小值
  int16_t hi;  ///< 最大值
};

/** @brief 标定类别，对应 valid_mask 中的一位。 */
enum class Category : uint16_t {
  RangeForward = 1u << 0,     ///< 超声前向偏移和比例
  RangeLateralYaw = 1u << 1,  ///< 超声横向偏移和安装偏航
  ImuLevel = 1u << 2,         ///< 加速度计水平零位
  ImuGyro = 1u << 3,          ///< 陀螺零偏和比例
  ArmJ0 = 1u << 4,            ///< 大臂脉宽/角度端点
  ArmJ1 = 1u << 5,            ///< 小臂脉宽/角度端点
  ArmJ2 = 1u << 6,            ///< 铲斗上下脉宽/角度端点
  ArmJ3 = 1u << 7,            ///< 铲斗旋转脉宽/角度端点
  ArmGeom = 1u << 8,          ///< 连杆长度和转轴位置
  ArmPoses = 1u << 9,         ///< 预设姿态
  ArmScoop = 1u << 10,        ///< 铲取前进距离
  ChassisScale = 1u << 11,    ///< 左右轮每计数距离比例
  All = 0x0FFFu               ///< 全部类别
};

/** @brief 保存一个标定项名称所需的缓冲区长度（含结尾的 0）。 */
const uint8_t kNameMaxLen = 28;

/**
 * @brief 按编号读取标定项描述。
 * @param[in] index 标定项编号。
 * @param[out] out 读出的描述；编号越界时全部填 0。
 */
void paramInfo(uint8_t index, ParamInfo& out);

/**
 * @brief 把标定项名称复制到缓冲区。
 * @param[in] index 标定项编号。
 * @param[out] buf 目标缓冲区，至少 kNameMaxLen 字节。
 * @param[in] len 缓冲区长度，单位字节。
 */
void name(uint8_t index, char* buf, uint8_t len);

/**
 * @brief 按名称查找标定项。
 * @param[in] name 标定项名称，以 0 结尾。
 * @param[out] index 找到时写入编号。
 * @return 找到时返回 true。
 */
bool find(const char* name, uint8_t& index);

/**
 * @brief 按编号读取标定值。
 * @param[in] id 标定项编号。
 * @return 标定值。
 */
int32_t get(Id id);

/**
 * @brief 按编号读取标定值。
 * @param[in] index 标定项编号。
 * @return 标定值；编号越界时返回 0。
 */
int32_t get(uint8_t index);

/**
 * @brief 修改标定值。
 * @param[in] id 标定项编号。
 * @param[in] value 新值。
 * @return 超出范围时拒绝修改并返回 false。
 * @note 修改成功会把该标定项所属的类别标记为已标定。
 */
bool set(Id id, int32_t value);

/**
 * @brief 修改标定值。
 * @param[in] index 标定项编号。
 * @param[in] value 新值。
 * @return 编号越界或超出范围时返回 false。
 */
bool set(uint8_t index, int32_t value);

/**
 * @brief 全部标定值恢复默认值，并清除有效掩码。
 * @note 不写 EEPROM。
 */
void defaults();

/**
 * @brief 从 EEPROM 的 A/B 双槽读取标定块。
 * @return 至少一个槽有效时返回 true；否则恢复默认值并返回 false。
 */
bool load();

/**
 * @brief 保存标定块到 EEPROM 的 A/B 双槽。
 * @return 写入并读回校验成功时返回 true。
 * @note 交替写入较旧的槽，单个槽损坏时仍能从另一个槽恢复。
 */
bool save();

/**
 * @brief 判断是否有修改还没有保存。
 * @return 有未保存修改时返回 true。
 */
bool dirty();

/**
 * @brief 读取有效类别掩码。
 * @return 每一位对应一个 Category。
 */
uint16_t validMask();

/**
 * @brief 判断一个类别是否已经标定。
 * @param[in] category 标定类别。
 * @return 该类别对应的位为 1 时返回 true。
 */
bool valid(Category category);

/**
 * @brief 判断一个标定项所属的类别是否已经标定。
 * @param[in] id 标定项编号。
 * @return 所属类别有效时返回 true。
 */
bool valid(Id id);

/**
 * @brief 设置或清除一个类别的有效位。
 * @param[in] category 标定类别。
 * @param[in] on true 表示标记为已标定。
 */
void setValid(Category category, bool on);

/**
 * @brief 清除指定类别的有效位，并把该类别的值恢复为默认值。
 * @param[in] mask 要清除的类别位，例如 static_cast<uint16_t>(Category::ArmGeom)。
 * @note 只改 RAM，不写 EEPROM。
 */
void reset(uint16_t mask);

}  // namespace cal