/**
 * @file src/config/eeprom_layout.h
 * @brief EEPROM 分区：配置表帧和标定块的地址。
 * @details
 * ATmega2560 有 4 KB EEPROM，PC 端的模拟 EEPROM 也按 4 KB 提供。
 *
 *   [0, 1024)       配置表帧（CONFIG_VERSION + 控制参数）
 *   [1024, 1280)    标定块 A 槽
 *   [1280, 1536)    标定块 B 槽
 *
 * 配置表只允许在清单末尾追加参数，给配置帧留出 1 KB 的空间；标定块使用
 * A/B 双槽，写入时交替使用，单个槽损坏时仍能从另一个槽恢复。
 */
#pragma once

#include <stdint.h>

namespace eeprom_layout {

const uint16_t kConfigAddr = 0;      ///< 配置表帧的起始地址
const uint16_t kCalSlotA = 1024;     ///< 标定块 A 槽的起始地址
const uint16_t kCalSlotB = 1280;     ///< 标定块 B 槽的起始地址
const uint16_t kCalSlotSize = 256;   ///< 每个标定槽的字节数
const uint16_t kEepromSize = 4096;   ///< EEPROM 的总字节数

}  // namespace eeprom_layout