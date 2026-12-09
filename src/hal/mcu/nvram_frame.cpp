/**
 * @file src/hal/mcu/nvram_frame.cpp
 * @brief 掉电保存数据的帧格式实现：标记、长度和 CRC-16 校验。
 */
#include "hal/mcu/nvram_frame.h"

namespace hal {
namespace nvram {

namespace {

const uint16_t kMagic = 0x5C17;
const uint16_t kHeader = 4;  // 标记 2 字节 + 长度 2 字节

/**
 * @brief 计算 CRC-16/CCITT-FALSE。
 * @param[in] data 数据缓冲区。
 * @param[in] len 数据长度，单位字节。
 * @param[in] crc 初始值（首次计算时传 0xFFFF，分段计算时传上一次的结果）。
 * @return 计算出的 CRC。
 * @note 多项式 0x1021，初始值 0xFFFF。
 */
uint16_t crc16(const uint8_t* data, uint16_t len, uint16_t crc) {
  for (uint16_t i = 0; i < len; ++i) {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
    for (uint8_t b = 0; b < 8; ++b) {
      crc = static_cast<uint16_t>((crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1);
    }
  }
  return crc;
}

}  // namespace

bool saveFrame(const void* data, uint16_t len) { return saveFrameAt(data, len, 0); }

bool saveFrameAt(const void* data, uint16_t len, uint16_t addr) {
  if (len == 0 || len > kMaxData) return false;
  // 帧尾不能越过 16 位地址空间
  if (static_cast<uint32_t>(addr) + kHeader + len + 2 > 65536UL) return false;
  const uint8_t* bytes = static_cast<const uint8_t*>(data);
  // CRC 覆盖标记、长度和数据
  uint8_t head[4] = {static_cast<uint8_t>(kMagic >> 8), static_cast<uint8_t>(kMagic & 0xFF),
                     static_cast<uint8_t>(len >> 8), static_cast<uint8_t>(len & 0xFF)};
  uint16_t crc = crc16(head, sizeof(head), 0xFFFF);
  crc = crc16(bytes, len, crc);

  for (uint8_t i = 0; i < sizeof(head); ++i) writeByte(static_cast<uint16_t>(addr + i), head[i]);
  for (uint16_t i = 0; i < len; ++i) {
    writeByte(static_cast<uint16_t>(addr + kHeader + i), bytes[i]);
  }
  writeByte(static_cast<uint16_t>(addr + kHeader + len), static_cast<uint8_t>(crc >> 8));
  writeByte(static_cast<uint16_t>(addr + kHeader + len + 1), static_cast<uint8_t>(crc & 0xFF));
  return true;
}

bool loadFrame(void* data, uint16_t len) { return loadFrameAt(data, len, 0); }

bool loadFrameAt(void* data, uint16_t len, uint16_t addr) {
  uint16_t stored_len = 0;
  if (!loadFrameAtMost(data, len, stored_len, addr)) return false;
  return stored_len == len;
}

bool loadFrameAtMost(void* data, uint16_t max_len, uint16_t& stored_len, uint16_t addr) {
  if (max_len == 0 || max_len > kMaxData) return false;
  if (static_cast<uint32_t>(addr) + kHeader + 2 > 65536UL) return false;
  uint8_t* bytes = static_cast<uint8_t*>(data);
  uint8_t head[4];
  for (uint8_t i = 0; i < sizeof(head); ++i) head[i] = readByte(static_cast<uint16_t>(addr + i));
  uint16_t magic = static_cast<uint16_t>((head[0] << 8) | head[1]);
  stored_len = static_cast<uint16_t>((head[2] << 8) | head[3]);
  if (magic != kMagic || stored_len == 0 || stored_len > kMaxData) return false;
  if (static_cast<uint32_t>(addr) + kHeader + stored_len + 2 > 65536UL) return false;

  // 逐字节读取并计算 CRC；只把目标缓冲区装得下的部分复制出去。
  uint16_t crc = crc16(head, sizeof(head), 0xFFFF);
  for (uint16_t i = 0; i < stored_len; ++i) {
    uint8_t b = readByte(static_cast<uint16_t>(addr + kHeader + i));
    crc = crc16(&b, 1, crc);
    if (i < max_len) bytes[i] = b;
  }
  uint16_t stored_crc = static_cast<uint16_t>(
      (readByte(static_cast<uint16_t>(addr + kHeader + stored_len)) << 8) |
      readByte(static_cast<uint16_t>(addr + kHeader + stored_len + 1)));
  return crc == stored_crc;
}

}  // namespace nvram
}  // namespace hal
