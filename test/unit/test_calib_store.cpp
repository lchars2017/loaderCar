/**
 * @file test/unit/test_calib_store.cpp
 * @brief 标定块存储测试：默认值、有效掩码、A/B 双槽和配置表短帧迁移。
 */
#include "config/calib.h"
#include "config/config.h"
#include "config/eeprom_layout.h"
#include "hal/hal.h"
#include "mock/mock_hal.h"
#include "test/framework/test.h"

namespace {

/**
 * @brief 判断指定地址上是否有一个帧头。
 * @param[in] addr 起始地址。
 * @return 标记字节正确时返回 true。
 */
bool hasFrameAt(uint16_t addr) {
  return mock::eeprom()[addr] == 0x5C && mock::eeprom()[addr + 1] == 0x17;
}

/**
 * @brief 破坏指定地址上的帧：翻转数据区的第一个字节。
 * @param[in] addr 起始地址。
 */
void corruptFrameAt(uint16_t addr) { mock::eeprom()[addr + 4] ^= 0xFF; }

}  // namespace

TEST(calib_store, defaults_and_mask) {
  cal::defaults();
  CHECK_EQ(0, cal::validMask());
  CHECK(!cal::dirty());
  CHECK(!cal::valid(cal::Category::RangeForward));

  // 设置一项会把所属类别标记为已标定
  CHECK(cal::set(cal::Id::range_l_fwd_mm, 140));
  CHECK_EQ(140, cal::get(cal::Id::range_l_fwd_mm));
  CHECK(cal::valid(cal::Category::RangeForward));
  CHECK(cal::dirty());
}

TEST(calib_store, save_and_load_roundtrip) {
  mock::eepromErase();
  cal::defaults();
  CHECK(cal::set(cal::Id::range_l_fwd_mm, 141));
  CHECK(cal::set(cal::Id::imu_pitch_zero_deg10, 25));
  CHECK(cal::set(cal::Id::arm_j0_us_min, 620));
  CHECK(cal::set(cal::Id::pose2_j1_deg10, 1180));
  CHECK(cal::save());
  CHECK(!cal::dirty());

  cal::defaults();
  CHECK_EQ(0, cal::validMask());
  CHECK(cal::load());
  CHECK_EQ(141, cal::get(cal::Id::range_l_fwd_mm));
  CHECK_EQ(25, cal::get(cal::Id::imu_pitch_zero_deg10));
  CHECK_EQ(620, cal::get(cal::Id::arm_j0_us_min));
  CHECK_EQ(1180, cal::get(cal::Id::pose2_j1_deg10));
  CHECK(cal::valid(cal::Category::RangeForward));
  CHECK(cal::valid(cal::Category::ImuLevel));
  CHECK(cal::valid(cal::Category::ArmJ0));
  CHECK(cal::valid(cal::Category::ArmPoses));
}

TEST(calib_store, alternate_slots_survive_one_corruption) {
  mock::eepromErase();
  cal::defaults();
  CHECK(cal::set(cal::Id::range_l_fwd_mm, 111));
  CHECK(cal::save());
  CHECK(hasFrameAt(eeprom_layout::kCalSlotA));
  CHECK(!hasFrameAt(eeprom_layout::kCalSlotB));

  CHECK(cal::set(cal::Id::range_l_fwd_mm, 222));
  CHECK(cal::save());
  CHECK(hasFrameAt(eeprom_layout::kCalSlotA));
  CHECK(hasFrameAt(eeprom_layout::kCalSlotB));

  // 最新的槽损坏后，仍能从较旧的槽恢复
  corruptFrameAt(eeprom_layout::kCalSlotB);
  cal::defaults();
  CHECK(cal::load());
  CHECK_EQ(111, cal::get(cal::Id::range_l_fwd_mm));

  // 较旧的槽也损坏后，没有可用数据，返回默认值
  corruptFrameAt(eeprom_layout::kCalSlotA);
  cal::defaults();
  CHECK(!cal::load());
  CHECK_EQ(0, cal::validMask());
}

TEST(calib_store, reset_restores_defaults_and_clears_bit) {
  cal::defaults();
  CHECK(cal::set(cal::Id::imu_pitch_zero_deg10, 40));
  CHECK(cal::valid(cal::Category::ImuLevel));
  cal::reset(static_cast<uint16_t>(cal::Category::ImuLevel));
  CHECK(!cal::valid(cal::Category::ImuLevel));
  CHECK_EQ(0, cal::get(cal::Id::imu_pitch_zero_deg10));
}

TEST(calib_store, config_short_frame_migrates_prefix) {
  mock::eepromErase();
  // 旧固件只有 wheel_base_mm 一个参数，版本号也低于当前版本
  struct OldConfig {
    uint16_t version;
    int16_t wheel_base_mm;
  } old = {2, 123};
  CHECK(hal::nvramSaveAt(&old, sizeof(old), eeprom_layout::kConfigAddr));

  cfg::defaults();
  CHECK(cfg::load());
  CHECK_EQ(123, cfg::get(cfg::Id::wheel_base_mm));
  // 旧帧里没有的参数保持默认值
  CHECK_EQ(300, cfg::get(cfg::Id::max_speed_mm_s));
}

TEST(calib_store, config_from_newer_version_is_rejected) {
  mock::eepromErase();
  struct FutureConfig {
    uint16_t version;
    int16_t value[2];
  } future = {99, {1, 2}};
  CHECK(hal::nvramSaveAt(&future, sizeof(future), eeprom_layout::kConfigAddr));
  cfg::defaults();
  CHECK(!cfg::load());
}

TEST(calib_store, calib_survives_config_erase) {
  mock::eepromErase();
  cal::defaults();
  CHECK(cal::set(cal::Id::range_l_fwd_mm, 150));
  CHECK(cal::save());

  // 配置表复位不影响标定槽
  cfg::defaults();
  CHECK(cfg::save());
  cal::defaults();
  CHECK(cal::load());
  CHECK_EQ(150, cal::get(cal::Id::range_l_fwd_mm));
}