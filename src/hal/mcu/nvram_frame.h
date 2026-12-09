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
 * @brief 把数据写入从指定地址开始的存储区，并附加标记、长度和 CRC。
 * @param[in] data 数据缓冲区。
 * @param[in] len 数据长度，单位字节，范围 1～kMaxData。
 * @param[in] addr 帧的起始地址。
 * @return 成功时返回 true；长度或地址不合法时返回 false。
 */
bool saveFrameAt(const void* data, uint16_t len, uint16_t addr);

/**
 * @brief 从存储区读出数据并校验。
 * @param[out] data 目标缓冲区，长度至少为 len。
 * @param[in] len 期望的数据长度，单位字节，范围 1～kMaxData。
 * @return 标记、长度或 CRC 不一致时返回 false。
 */
bool loadFrame(void* data, uint16_t len);

/**
 * @brief 从指定地址读出数据并校验，要求长度正好等于 len。
 * @param[out] data 目标缓冲区，长度至少为 len。
 * @param[in] len 期望的数据长度，单位字节，范围 1～kMaxData。
 * @param[in] addr 帧的起始地址。
 * @return 标记、长度或 CRC 不一致时返回 false。
 */
bool loadFrameAt(void* data, uint16_t len, uint16_t addr);

/**
 * @brief 从指定地址读出长度不超过 max_len 的数据并校验。
 * @param[out] data 目标缓冲区，长度至少为 max_len。
 * @param[in] max_len 目标缓冲区的容量，单位字节，范围 1～kMaxData。
 * @param[out] stored_len 存储区中记录的实际数据长度，单位字节。
 * @param[in] addr 帧的起始地址。
 * @return 标记、长度或 CRC 不一致时返回 false。
 * @note 存储的数据比 max_len 长时只复制前 max_len 字节，stored_len 仍返回真实长度；
 *       调用方可以据此判断是否来自更新的固件。
 */
bool loadFrameAtMost(void* data, uint16_t max_len, uint16_t& stored_len, uint16_t addr);

}  // namespace nvram
}  // namespace hal