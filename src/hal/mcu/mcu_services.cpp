/**
 * @file src/hal/mcu/mcu_services.cpp
 * @brief MCU 服务：时间、GPIO、看门狗、Flash 读取和 EEPROM 的字节访问。
 * @details
 * 只有 hal/ 和 osa/ 可以包含 Arduino.h 和操作寄存器。
 */
#include <Arduino.h>
#include <EEPROM.h>
#include <avr/pgmspace.h>
#include <avr/wdt.h>

#include "hal/hal.h"
#include "hal/mcu/nvram_frame.h"

namespace hal {

uint32_t millis() { return ::millis(); }
uint32_t micros() { return ::micros(); }

void pinConfig(uint8_t pin, PinMode mode) {
  switch (mode) {
    case PinInputPullup:
      pinMode(pin, INPUT_PULLUP);
      break;
    case PinOutput:
      pinMode(pin, OUTPUT);
      break;
    case PinInput:
    default:
      pinMode(pin, INPUT);
      break;
  }
}

void pinWrite(uint8_t pin, bool level) { digitalWrite(pin, level ? HIGH : LOW); }

bool pinRead(uint8_t pin) { return digitalRead(pin) != LOW; }

void watchdogEnable(uint16_t ms) {
  // ATmega2560 的看门狗只有固定的几档超时时间，取不小于 ms 的最小一档
  uint8_t timeout = WDTO_2S;
  if (ms <= 15) timeout = WDTO_15MS;
  else if (ms <= 30) timeout = WDTO_30MS;
  else if (ms <= 60) timeout = WDTO_60MS;
  else if (ms <= 120) timeout = WDTO_120MS;
  else if (ms <= 250) timeout = WDTO_250MS;
  else if (ms <= 500) timeout = WDTO_500MS;
  else if (ms <= 1000) timeout = WDTO_1S;
  else if (ms <= 2000) timeout = WDTO_2S;
  else if (ms <= 4000) timeout = WDTO_4S;
  else timeout = WDTO_8S;
  wdt_enable(timeout);
}

void watchdogFeed() { wdt_reset(); }

uint8_t flashReadByte(const void* addr) {
  return pgm_read_byte(reinterpret_cast<PGM_VOID_P>(addr));
}

void flashRead(void* dst, const void* src, uint16_t len) {
  memcpy_P(dst, reinterpret_cast<PGM_VOID_P>(src), len);
}

bool nvramLoad(void* data, uint16_t len) { return nvram::loadFrame(data, len); }
bool nvramSave(const void* data, uint16_t len) { return nvram::saveFrame(data, len); }

}  // namespace hal

// EEPROM 的字节访问，供 nvram_frame 使用
namespace hal {
namespace nvram {

uint8_t readByte(uint16_t addr) { return EEPROM.read(addr); }

void writeByte(uint16_t addr, uint8_t value) {
  // EEPROM.update 只在数值变化时写入，减少擦写次数
  EEPROM.update(addr, value);
}

}  // namespace nvram
}  // namespace hal
