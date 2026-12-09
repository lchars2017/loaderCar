/**
 * @file src/config/calib.cpp
 * @brief 标定块实现：范围检查、名称查找、有效掩码和 EEPROM A/B 双槽存取。
 */
#include "config/calib.h"

#include <string.h>

#include "config/eeprom_layout.h"
#include "hal/hal.h"

namespace cal {
namespace {

// 参数描述表和名称字符串放在 Flash 中，不占用 RAM。
#if defined(ARDUINO)
#include <avr/pgmspace.h>
#define CAL_PROGMEM PROGMEM
#else
#define CAL_PROGMEM
#endif

#define CAL_INFO(name, def, lo, hi) {def, lo, hi},
const ParamInfo kInfo[] CAL_PROGMEM = {CAL_TABLE(CAL_INFO)};
#undef CAL_INFO

#define CAL_NAME(name, def, lo, hi) #name "\0"
const char kNames[] CAL_PROGMEM = {CAL_TABLE(CAL_NAME)};
#undef CAL_NAME

/** @brief EEPROM 中保存的标定数据。 */
struct CalStored {
  uint16_t version;     ///< CAL_VERSION
  uint16_t seq;         ///< 保存序号，A/B 槽选择较新的一槽
  uint16_t valid_mask;  ///< 已标定类别
  int16_t value[kCount]; ///< 标定值
};

static_assert(sizeof(CalStored) + 6 <= eeprom_layout::kCalSlotSize,
              "calibration frame does not fit in one slot");

CalStored g_data = {
    CAL_VERSION,
    0,
    0,
    {
#define CAL_DEF(name, def, lo, hi) def,
        CAL_TABLE(CAL_DEF)
#undef CAL_DEF
    },
};

bool g_dirty = false;  ///< 有修改但没有保存

/**
 * @brief 计算第 index 个标定项名称在名称字符串表中的偏移。
 * @param[in] index 标定项编号。
 * @return 字节偏移。
 */
uint16_t nameOffset(uint8_t index) {
  uint16_t off = 0;
  while (index-- > 0) {
    while (hal::flashReadByte(kNames + off) != 0) ++off;
    ++off;
  }
  return off;
}

/** @brief 标定项编号在清单中的顺序常量，用来把编号映射到类别。 */
const uint8_t kRangeFirst = static_cast<uint8_t>(Id::range_l_fwd_mm);
const uint8_t kImuFirst = static_cast<uint8_t>(Id::imu_pitch_zero_deg10);
const uint8_t kArmJ0 = static_cast<uint8_t>(Id::arm_j0_us_min);
const uint8_t kArmJ1 = static_cast<uint8_t>(Id::arm_j1_us_min);
const uint8_t kArmJ2 = static_cast<uint8_t>(Id::arm_j2_us_min);
const uint8_t kArmJ3 = static_cast<uint8_t>(Id::arm_j3_us_min);
const uint8_t kArmGeomFirst = static_cast<uint8_t>(Id::arm_boom_mm);
const uint8_t kArmScoop = static_cast<uint8_t>(Id::arm_scoop_forward_mm);
const uint8_t kPoseFirst = static_cast<uint8_t>(Id::pose0_j0_deg10);
const uint8_t kPoseLast = static_cast<uint8_t>(Id::pose6_j3_deg10);
const uint8_t kChassisFirst = static_cast<uint8_t>(Id::wheel_l_scale_pm);

/**
 * @brief 返回一个标定项所属类别的位。
 * @param[in] index 标定项编号。
 * @return 类别位；编号越界时返回 0。
 */
uint16_t categoryOf(uint8_t index) {
  if (index < kRangeFirst + 8) {
    uint8_t n = static_cast<uint8_t>(index - kRangeFirst);
    // 顺序：前向、前向、横向、横向、偏航、偏航、比例、比例
    if (n == 0 || n == 1 || n == 6 || n == 7) {
      return static_cast<uint16_t>(Category::RangeForward);
    }
    return static_cast<uint16_t>(Category::RangeLateralYaw);
  }
  if (index >= kImuFirst && index < kImuFirst + 4) {
    uint8_t n = static_cast<uint8_t>(index - kImuFirst);
    return static_cast<uint16_t>(n < 2 ? Category::ImuLevel : Category::ImuGyro);
  }
  if (index >= kArmJ0 && index < kArmJ0 + 4) return static_cast<uint16_t>(Category::ArmJ0);
  if (index >= kArmJ1 && index < kArmJ1 + 4) return static_cast<uint16_t>(Category::ArmJ1);
  if (index >= kArmJ2 && index < kArmJ2 + 4) return static_cast<uint16_t>(Category::ArmJ2);
  if (index >= kArmJ3 && index < kArmJ3 + 4) return static_cast<uint16_t>(Category::ArmJ3);
  if (index >= kArmGeomFirst && index < kArmScoop) return static_cast<uint16_t>(Category::ArmGeom);
  if (index == kArmScoop) return static_cast<uint16_t>(Category::ArmScoop);
  if (index >= kPoseFirst && index <= kPoseLast) return static_cast<uint16_t>(Category::ArmPoses);
  if (index >= kChassisFirst && index < kChassisFirst + 2) {
    return static_cast<uint16_t>(Category::ChassisScale);
  }
  return 0;
}

/**
 * @brief 判断一个值是否在标定项的范围内。
 * @param[in] index 标定项编号。
 * @param[in] value 待检查的值。
 * @return 合法时返回 true。
 */
bool inRange(uint8_t index, int32_t value) {
  ParamInfo p;
  paramInfo(index, p);
  return value >= p.lo && value <= p.hi;
}

/**
 * @brief 把序号按无符号回绕比较，判断 a 是否比 b 新。
 * @param[in] a 序号 a。
 * @param[in] b 序号 b。
 * @return a 比 b 新时返回 true。
 */
bool seqNewer(uint16_t a, uint16_t b) { return static_cast<int16_t>(a - b) > 0; }

/**
 * @brief 把一组默认值填入标定数据结构。
 * @param[out] out 目标结构。
 */
void fillDefaults(CalStored& out) {
  out.version = CAL_VERSION;
  out.seq = 0;
  out.valid_mask = 0;
  for (uint8_t i = 0; i < kCount; ++i) {
    ParamInfo p;
    paramInfo(i, p);
    out.value[i] = p.def;
  }
}

/**
 * @brief 从一个 EEPROM 槽读取并校验标定数据。
 * @param[in] addr 槽的起始地址。
 * @param[out] out 读出的数据；没有有效数据时内容未定义。
 * @param[out] len 存储区中记录的实际长度，单位字节。
 * @return 标记、长度、版本、CRC 或范围任一不合法时返回 false。
 * @note 旧版本的短帧会保留公共前缀，新增字段使用默认值。
 */
bool readSlot(uint16_t addr, CalStored& out, uint16_t& len) {
  fillDefaults(out);
  if (!hal::nvramLoadAtMost(&out, sizeof(out), len, addr)) return false;
  const uint16_t kHeader = 6;  // version + seq + valid_mask
  if (len < kHeader || ((len - kHeader) % sizeof(int16_t)) != 0) return false;
  uint16_t stored_count = static_cast<uint16_t>((len - kHeader) / sizeof(int16_t));
  if (out.version == 0 || out.version > CAL_VERSION || stored_count > kCount) return false;
  for (uint16_t i = 0; i < stored_count; ++i) {
    if (!inRange(static_cast<uint8_t>(i), out.value[i])) return false;
  }
  out.valid_mask &= static_cast<uint16_t>(Category::All);
  return true;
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

int32_t get(Id id) { return get(static_cast<uint8_t>(id)); }

int32_t get(uint8_t index) { return index < kCount ? g_data.value[index] : 0; }

bool set(Id id, int32_t value) { return set(static_cast<uint8_t>(id), value); }

bool set(uint8_t index, int32_t value) {
  if (index >= kCount || value < -32768 || value > 32767) return false;
  if (!inRange(index, value)) return false;
  uint16_t bit = categoryOf(index);
  int16_t v = static_cast<int16_t>(value);
  if (v == g_data.value[index] && (g_data.valid_mask & bit) != 0) return true;
  g_data.value[index] = v;
  g_data.valid_mask = static_cast<uint16_t>(g_data.valid_mask | bit);
  g_dirty = true;
  return true;
}

void defaults() {
  fillDefaults(g_data);
  g_dirty = false;
}

bool load() {
  CalStored a;
  CalStored b;
  uint16_t len_a = 0;
  uint16_t len_b = 0;
  bool ok_a = readSlot(eeprom_layout::kCalSlotA, a, len_a);
  bool ok_b = readSlot(eeprom_layout::kCalSlotB, b, len_b);
  const CalStored* chosen = 0;
  if (ok_a && ok_b) {
    chosen = seqNewer(a.seq, b.seq) ? &a : &b;
  } else if (ok_a) {
    chosen = &a;
  } else if (ok_b) {
    chosen = &b;
  }
  if (chosen == 0) {
    defaults();
    return false;
  }
  g_data.version = chosen->version;
  g_data.seq = chosen->seq;
  g_data.valid_mask = chosen->valid_mask;
  for (uint8_t i = 0; i < kCount; ++i) g_data.value[i] = chosen->value[i];
  g_dirty = false;
  return true;
}

bool save() {
  CalStored a;
  CalStored b;
  uint16_t len_a = 0;
  uint16_t len_b = 0;
  bool ok_a = readSlot(eeprom_layout::kCalSlotA, a, len_a);
  bool ok_b = readSlot(eeprom_layout::kCalSlotB, b, len_b);

  uint16_t target = eeprom_layout::kCalSlotA;
  uint16_t seq = 0;
  if (ok_a && ok_b) {
    bool a_newer = seqNewer(a.seq, b.seq);
    seq = a_newer ? a.seq : b.seq;
    target = a_newer ? eeprom_layout::kCalSlotB : eeprom_layout::kCalSlotA;
  } else if (ok_a) {
    seq = a.seq;
    target = eeprom_layout::kCalSlotB;
  } else if (ok_b) {
    seq = b.seq;
    target = eeprom_layout::kCalSlotA;
  }

  CalStored out;
  out.version = CAL_VERSION;
  out.seq = static_cast<uint16_t>(seq + 1);
  out.valid_mask = g_data.valid_mask;
  for (uint8_t i = 0; i < kCount; ++i) out.value[i] = g_data.value[i];
  if (!hal::nvramSaveAt(&out, sizeof(out), target)) return false;

  // 写后读回校验；失败时旧槽仍然保留。
  CalStored check;
  uint16_t check_len = 0;
  if (!readSlot(target, check, check_len)) return false;
  if (check.version != out.version || check.seq != out.seq || check.valid_mask != out.valid_mask) {
    return false;
  }
  for (uint8_t i = 0; i < kCount; ++i) {
    if (check.value[i] != out.value[i]) return false;
  }
  g_data.version = out.version;
  g_data.seq = out.seq;
  g_dirty = false;
  return true;
}

bool dirty() { return g_dirty; }

uint16_t validMask() { return g_data.valid_mask; }

bool valid(Category category) {
  return (g_data.valid_mask & static_cast<uint16_t>(category)) != 0;
}

bool valid(Id id) { return (g_data.valid_mask & categoryOf(static_cast<uint8_t>(id))) != 0; }

void setValid(Category category, bool on) {
  uint16_t bit = static_cast<uint16_t>(category);
  uint16_t before = g_data.valid_mask;
  if (on) {
    g_data.valid_mask = static_cast<uint16_t>(g_data.valid_mask | bit);
  } else {
    g_data.valid_mask = static_cast<uint16_t>(g_data.valid_mask & ~bit);
  }
  if (g_data.valid_mask != before) g_dirty = true;
}

void reset(uint16_t mask) {
  for (uint8_t i = 0; i < kCount; ++i) {
    if ((categoryOf(i) & mask) != 0) {
      ParamInfo p;
      paramInfo(i, p);
      g_data.value[i] = p.def;
    }
  }
  g_data.valid_mask = static_cast<uint16_t>(g_data.valid_mask & ~mask);
  g_dirty = true;
}

}  // namespace cal