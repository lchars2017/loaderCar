/**
 * @file src/hal/mcu/nvram_frame.h
 * @brief 掉电保存数据的存储格式。
 * @details
 * 这部分逻辑与硬件无关，在小车和 PC 上是同一份代码：
 *
 *   [标记 2 字节][长度 2 字节][数据][CRC 2 字节]
 *
 * 标记、长度或 CRC 不一致时，读取失败（数据损坏，或者从来没有保存过）。
 * 底层的字节读写由 MCU 服务（EEPROM）或测试用的模拟实现提供。
 */
#pragma once

#include <stdint.h>

namespace hal {
namespace nvram {

const uint16_t kMaxData = 1018; ///< 可以保存的数据的最大长度，单位字节

/**
 * @brief 从存储区读取一个字节。
 * @param[in] addr 地址，从 0 开始。
 * @return 读出的字节。
 */
uint8_t readByte(uint16_t addr);

/**
 * @brief 向存储区写入一个字节。
 * @param[in] addr 地址，从 0 开始。
 * @param[in] value 要写入的字节。
 */
void writeByte(uint16_t addr, uint8_t value);

/**
 * @brief 把数据写入存储区，并附加标记、长度和 CRC。
 * @param[in] data 数据缓冲区。
 * @param[in] len 数据长度，单位字节，范围 1～kMaxData。
 * @return 成功时返回 true；长度不合法时返回 false。
 */
bool saveFrame(const void* data, uint16_t len);

/**
 * @brief 从存储区读出数据并校验。
 * @param[out] data 目标缓冲区，长度至少为 len。
 * @param[in] len 期望的数据长度，单位字节，范围 1～kMaxData。
 * @return 标记、长度或 CRC 不一致时返回 false。
 */
bool loadFrame(void* data, uint16_t len);

}  // namespace nvram
}  // namespace hal