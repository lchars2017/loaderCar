/**
 * @file test/unit/test_config.cpp
 * @brief 配置表的单元测试：默认值、名称查找、范围检查和 EEPROM 存取。
 */
#include "config/config.h"
#include "hal/mcu/nvram_frame.h"
#include "mock/mock_hal.h"
#include "test/framework/test.h"

using cfg::Id;

namespace {
/**
 * @brief 与 config.cpp 中 EEPROM 数据结构相同的布局。
 * @note 用来模拟「版本号不同」等情况。
 */
struct StoredData {
  uint16_t version;
  int16_t value[cfg::kCount];
};
}  // namespace

TEST(config, defaults_are_within_range) {
  cfg::defaults();
  for (uint8_t i = 0; i < cfg::kCount; ++i) {
    cfg::ParamInfo p;
    cfg::paramInfo(i, p);
    CHECK(p.lo <= p.hi);
    CHECK(p.lo <= p.def && p.def <= p.hi);
    CHECK_EQ(p.def, cfg::get(i));
  }
}

TEST(config, name_lookup_roundtrip) {
  for (uint8_t i = 0; i < cfg::kCount; ++i) {
    char name[cfg::kNameMaxLen];  // 最长的参数名称有 24 个字符
    cfg::name(i, name, sizeof(name));
    CHECK(name[0] != 0);
    uint8_t found = 0xFF;
    CHECK(cfg::find(name, found));
    CHECK_EQ(i, found);
  }
  uint8_t found = 0;
  CHECK(!cfg::find("no_such_parameter", found));
}

TEST(config, set_rejects_out_of_range) {
  cfg::defaults();
  CHECK(cfg::set(Id::max_speed_mm_s, 250));
  CHECK_EQ(250, cfg::get(Id::max_speed_mm_s));
  // 最大值是 1000，最小值是 20
  CHECK(!cfg::set(Id::max_speed_mm_s, 1001));
  CHECK(!cfg::set(Id::max_speed_mm_s, 19));
  CHECK(!cfg::set(cfg::kCount, 1));
  CHECK_EQ(250, cfg::get(Id::max_speed_mm_s));  // 被拒绝的修改不生效
}

TEST(config, save_and_load) {
  mock::eepromErase();
  cfg::defaults();
  CHECK(!cfg::load());  // 从来没有保存过

  cfg::set(Id::max_speed_mm_s, 250);
  cfg::set(Id::pose3_j2_deg10, 456);
  CHECK(cfg::save());

  cfg::defaults();       // 模拟重新上电
  CHECK(cfg::load());
  CHECK_EQ(250, cfg::get(Id::max_speed_mm_s));
  CHECK_EQ(456, cfg::get(Id::pose3_j2_deg10));
}

TEST(config, corrupted_data_falls_back_to_defaults) {
  mock::eepromErase();
  cfg::defaults();
  cfg::set(Id::max_speed_mm_s, 250);
  CHECK(cfg::save());

  // 破坏数据区中的一个字节：CRC 不一致
  mock::eeprom()[10] ^= 0xFF;
  cfg::defaults();
  CHECK(!cfg::load());
  CHECK_EQ(300, cfg::get(Id::max_speed_mm_s));  // 恢复为默认值
}

TEST(config, different_version_falls_back_to_defaults) {
  mock::eepromErase();
  // 用新的版本号保存，CRC 是正确的
  StoredData data;
  data.version = CONFIG_VERSION + 1;
  for (uint8_t i = 0; i < cfg::kCount; ++i) data.value[i] = cfg::get(i);
  CHECK(hal::nvramSave(&data, sizeof(data)));

  cfg::defaults();
  CHECK(!cfg::load());
}

TEST(config, value_out_of_range_in_eeprom_is_rejected) {
  mock::eepromErase();
  StoredData data;
  data.version = CONFIG_VERSION;
  for (uint8_t i = 0; i < cfg::kCount; ++i) data.value[i] = cfg::get(i);
  data.value[static_cast<uint8_t>(Id::max_speed_mm_s)] = 30000;  // 超出最大值
  CHECK(hal::nvramSave(&data, sizeof(data)));
  cfg::defaults();
  CHECK(!cfg::load());
}
