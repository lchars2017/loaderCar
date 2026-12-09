/**
 * @file src/config/config.h
 * @brief 配置表的存取接口。
 * @details
 *   cfg::get(cfg::Id::max_speed_mm_s)          运行时读取
 *   cfg::set(cfg::Id::max_speed_mm_s, 250)     修改，超出最小值和最大值时返回 false
 *   cfg::load()                                上电时从 EEPROM 读取
 *   cfg::save()                                保存到 EEPROM
 *
 * 参数名称的字符串保存在 Flash 中，串口调试命令按名称查找参数。
 */
#pragma once

#include <stdint.h>

#include "config/config_table.h"

namespace cfg {

/** @brief 配置项编号，由 CONFIG_TABLE 清单生成。 */
enum class Id : uint8_t {
#define CFG_ENUM(name, def, lo, hi) name,
  CONFIG_TABLE(CFG_ENUM)
#undef CFG_ENUM
      Count
};

/** @brief 运行时可以修改的参数个数。 */
constexpr uint8_t kCount = static_cast<uint8_t>(Id::Count);

/** @brief 一个参数的取值范围。 */
struct ParamInfo {
  int16_t def; ///< 默认值
  int16_t lo;  ///< 最小值
  int16_t hi;  ///< 最大值
};

/**
 * @brief 按编号读取参数描述。
 * @param[in] index 参数编号。
 * @param[out] out 读出的描述；编号越界时全部填 0。
 */
void paramInfo(uint8_t index, ParamInfo& out);

/**
 * @brief 把参数名称复制到缓冲区。
 * @param[in] index 参数编号。
 * @param[out] buf 目标缓冲区，至少 kNameMaxLen 字节，否则名称会被截断。
 * @param[in] len 缓冲区长度，单位字节。
 */
void name(uint8_t index, char* buf, uint8_t len);

/** @brief 保存一个参数名称所需的缓冲区长度（含结尾的 0）。新增更长的名称时要加大。 */
const uint8_t kNameMaxLen = 28;

/**
 * @brief 按名称查找参数。
 * @param[in] name 参数名称，以 0 结尾。
 * @param[out] index 找到时写入参数编号。
 * @return 找到时返回 true。
 */
bool find(const char* name, uint8_t& index);

/**
 * @brief 按编号读取参数值。
 * @param[in] id 参数编号。
 * @return 参数值。
 */
int32_t get(Id id);

/**
 * @brief 按编号读取参数值。
 * @param[in] index 参数编号。
 * @return 参数值；编号越界时返回 0。
 */
int32_t get(uint8_t index);

/**
 * @brief 按编号读取参数值，并转换为 16 位。
 * @param[in] id 参数编号。
 * @return 参数值。
 */
inline int16_t getI16(Id id) { return static_cast<int16_t>(get(id)); }

/**
 * @brief 修改参数。
 * @param[in] id 参数编号。
 * @param[in] value 新值。
 * @return 超出最小值和最大值时拒绝修改并返回 false。
 */
bool set(Id id, int32_t value);

/**
 * @brief 修改参数。
 * @param[in] index 参数编号。
 * @param[in] value 新值。
 * @return 编号越界或超出范围时返回 false。
 */
bool set(uint8_t index, int32_t value);

/**
 * @brief 全部参数恢复为默认值。
 * @note 不写 EEPROM。
 */
void defaults();

/**
 * @brief 从 EEPROM 读取配置。
 * @return 版本号或 CRC 不一致时恢复默认值并返回 false。
 */
bool load();

/**
 * @brief 保存配置到 EEPROM。
 * @return 成功时返回 true。
 */
bool save();

/**
 * @brief 判断是否有修改还没有保存。
 * @return 有未保存修改时返回 true。
 */
bool dirty();

}  // namespace cfg