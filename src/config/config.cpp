/**
 * @file src/config/config.cpp
 * @brief 配置表实现：范围检查、名称查找和 EEPROM 存取。
 */
#include "config/config.h"

#include <string.h>

#include "config/eeprom_layout.h"
#include "hal/hal.h"

namespace cfg {
namespace {

// 参数描述表和名称字符串放在 Flash 中，不占用 RAM。
#if defined(ARDUINO)
#include <avr/pgmspace.h>
#define CFG_PROGMEM PROGMEM
#else
#define CFG_PROGMEM
#endif

#define CFG_INFO(name, def, lo, hi) {def, lo, hi},
const ParamInfo kInfo[] CFG_PROGMEM = {CONFIG_TABLE(CFG_INFO)};
#undef CFG_INFO

#define CFG_NAME(name, def, lo, hi) #name "\0"
const char kNames[] CFG_PROGMEM = {CONFIG_TABLE(CFG_NAME)};
#undef CFG_NAME

// EEPROM 中保存的数据：版本号 + 参数
struct ConfigData {
  uint16_t version;
  int16_t value[kCount];
};

// 配置帧必须完整地放在标定块之前
static_assert(sizeof(ConfigData) <= eeprom_layout::kCalSlotA,
              "config frame overlaps calibration slots");

ConfigData g_data = {
    CONFIG_VERSION,
    {
#define CFG_DEF(name, def, lo, hi) def,
        CONFIG_TABLE(CFG_DEF)
#undef CFG_DEF
    },
};

bool g_dirty = false;  // 有修改但没有保存

/**
 * @brief 计算第 index 个参数名称在名称字符串表中的偏移。
 * @param[in] index 参数编号。
 * @return 字节偏移。
 * @note 名称字符串在 Flash 中按 0 分隔连续存放。
 */
uint16_t nameOffset(uint8_t index) {
  uint16_t off = 0;
  while (index-- > 0) {
    while (hal::flashReadByte(kNames + off) != 0) ++off;
    ++off;  // 跳过结尾的 0
  }
  return off;
}

}  // namespace

void paramInfo(uint8_t index, ParamInfo& out) {
  if (index >= kCount) {
    out.def = 0;
    out.lo = 0;
    out.hi = 0;
    return;
  }
  hal::flashRead(&out, kInfo + index, sizeof(out));
}

void name(uint8_t index, char* buf, uint8_t len) {
  if (index >= kCount || len == 0) {
    if (len) buf[0] = 0;
    return;
  }
  uint16_t off = nameOffset(index);
  uint8_t n = 0;
  while (n + 1 < len) {
    char c = static_cast<char>(hal::flashReadByte(kNames + off + n));
    if (c == 0) break;
    buf[n++] = c;
  }
  buf[n] = 0;
}

bool find(const char* query, uint8_t& index) {
  uint16_t off = 0;
  for (uint8_t i = 0; i < kCount; ++i) {
    uint16_t p = off;
    uint8_t k = 0;
    while (true) {
      char c = static_cast<char>(hal::flashReadByte(kNames + p));
      if (c == 0 && query[k] == 0) {
        index = i;
        return true;
      }
      if (c != query[k]) break;
      ++p;
      ++k;
    }
    while (hal::flashReadByte(kNames + off) != 0) ++off;
    ++off;
  }
  return false;
}

// 编号越界（例如 cfg::Id::Count，用来表示「没有这一项」）时返回 0，不读取数组之外的内存
int32_t get(Id id) { return get(static_cast<uint8_t>(id)); }
int32_t get(uint8_t index) { return index < kCount ? g_data.value[index] : 0; }

bool set(Id id, int32_t value) { return set(static_cast<uint8_t>(id), value); }

bool set(uint8_t index, int32_t value) {
  if (index >= kCount || value < -32768 || value > 32767) return false;
  ParamInfo p;
  paramInfo(index, p);
  if (value < p.lo || value > p.hi) return false;
  int16_t v = static_cast<int16_t>(value);
  if (v == g_data.value[index]) return true;
  g_data.value[index] = v;
  g_dirty = true;
  return true;
}

void defaults() {
  for (uint8_t i = 0; i < kCount; ++i) {
    ParamInfo p;
    paramInfo(i, p);
    g_data.value[i] = p.def;
  }
  g_dirty = false;
}

bool load() {
  // 先填默认值，旧版本帧里没有的新参数保持默认值。
  ConfigData stored;
  stored.version = CONFIG_VERSION;
  for (uint8_t i = 0; i < kCount; ++i) {
    ParamInfo p;
    paramInfo(i, p);
    stored.value[i] = p.def;
  }
  uint16_t stored_len = 0;
  if (!hal::nvramLoadAtMost(&stored, sizeof(stored), stored_len, eeprom_layout::kConfigAddr)) return false;
  // 负载至少包含版本号，并且参数个数按 int16 对齐。
  if (stored_len < sizeof(uint16_t) || ((stored_len - sizeof(uint16_t)) % sizeof(int16_t)) != 0) return false;
  uint16_t stored_count =
      static_cast<uint16_t>((stored_len - sizeof(uint16_t)) / sizeof(int16_t));
  // 来自更新固件的帧不能按当前布局解释；旧版本帧按前缀迁移。
  if (stored_count > kCount || stored.version > CONFIG_VERSION || stored.version == 0) return false;
  // 逐项检查范围。EEPROM 中的数值合法时才会被采用。
  for (uint16_t i = 0; i < stored_count; ++i) {
    ParamInfo p;
    paramInfo(static_cast<uint8_t>(i), p);
    if (stored.value[i] < p.lo || stored.value[i] > p.hi) return false;
  }
  memcpy(&g_data, &stored, sizeof(g_data));
  g_dirty = false;
  return true;
}

bool save() {
  g_data.version = CONFIG_VERSION;
  if (!hal::nvramSaveAt(&g_data, sizeof(g_data), eeprom_layout::kConfigAddr)) return false;
  g_dirty = false;
  return true;
}

bool dirty() { return g_dirty; }

}  // namespace cfg
