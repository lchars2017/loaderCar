/**
 * @file test/mock/mock_hal.cpp
 * @brief 模拟 HAL 的实现：虚拟时钟、模拟测距、模拟 EEPROM 和 MCU 服务的空实现。
 */
#include "mock/mock_hal.h"

#include <string.h>

#include "hal/mcu/nvram_frame.h"

namespace mock {

namespace {

const uint8_t kPinCount = 70;

uint32_t g_now_us = 0;
uint8_t g_eeprom[mock::kEepromSize];
hal::PinMode g_pin_mode[kPinCount];
bool g_pin_level[kPinCount];
uint16_t g_free_ram = 4096;
hal::ResetReason g_reset_reason = hal::ResetPowerOn;

}  // namespace

uint32_t nowUs() { return g_now_us; }
void setTimeUs(uint32_t t) { g_now_us = t; }
void advanceUs(uint32_t us) { g_now_us += us; }

// ---- 测距传感器 ----
void RangeSensor::trigger() {
  ++triggers;
  if (hang) return;
  lastTriggerUs = g_now_us;
  pending = false;
  awaiting = true;
  if (lostAfterEcho != 0 && triggers > lostAfterEcho) return;  // 没有回波
  double mm = distance != 0 ? distance() : -1.0;
  if (mm < 0) return;  // 没有回波
  uint32_t echo_us = static_cast<uint32_t>(mm * 2000.0 / 343.0);
  sample.t_us = 0;
  sample.echo_us = static_cast<uint16_t>(echo_us);
  sample.status = hal::RangeOk;
  pending = true;
  dueUs = g_now_us + echoDelayUs;
}

bool RangeSensor::pop(hal::RangeSample& s) {
  // 行为与真实驱动一致：有回波时在回波到达之后给出样本；
  // 发出触发后 60 ms 内没有回波，给出「无回波」样本。
  if (!awaiting) return false;
  if (pending) {
    if (g_now_us < dueUs) return false;
    pending = false;
    awaiting = false;
    sample.t_us = g_now_us;
    s = sample;
    return true;
  }
  if (g_now_us - lastTriggerUs < 60000UL) return false;
  awaiting = false;
  s.t_us = g_now_us;
  s.echo_us = 0;
  s.status = hal::RangeNoEcho;
  return true;
}

// ---- 模拟 EEPROM 和 Flash ----
uint8_t* eeprom() { return g_eeprom; }
void eepromErase() { memset(g_eeprom, 0xFF, sizeof(g_eeprom)); }

// ---- GPIO 与 MCU 诊断 ----
void gpioReset() {
  for (uint8_t i = 0; i < kPinCount; ++i) {
    g_pin_mode[i] = hal::PinInput;
    g_pin_level[i] = false;
  }
}

hal::PinMode gpioMode(uint8_t pin) {
  return pin < kPinCount ? g_pin_mode[pin] : hal::PinInput;
}

bool gpioLevel(uint8_t pin) { return pin < kPinCount ? g_pin_level[pin] : false; }

void setFreeRam(uint16_t bytes) { g_free_ram = bytes; }

void setResetReason(hal::ResetReason reason) { g_reset_reason = reason; }

}  // namespace mock

// ---- hal 的 MCU 服务 ----
namespace hal {

uint32_t millis() { return mock::nowUs() / 1000UL; }
uint32_t micros() { return mock::nowUs(); }

void pinConfig(uint8_t pin, PinMode mode) {
  if (pin < mock::kPinCount) mock::g_pin_mode[pin] = mode;
}
void pinWrite(uint8_t pin, bool level) {
  if (pin < mock::kPinCount) mock::g_pin_level[pin] = level;
}
bool pinRead(uint8_t pin) { return pin < mock::kPinCount ? mock::g_pin_level[pin] : false; }

uint16_t freeRam() { return mock::g_free_ram; }
ResetReason resetReason() { return mock::g_reset_reason; }

static bool g_watchdog = false;
void watchdogEnable(uint16_t) { g_watchdog = true; }
void watchdogFeed() {}

bool nvramLoad(void* data, uint16_t len) { return nvram::loadFrame(data, len); }
bool nvramSave(const void* data, uint16_t len) { return nvram::saveFrame(data, len); }
bool nvramLoadAt(void* data, uint16_t len, uint16_t addr) {
  return nvram::loadFrameAt(data, len, addr);
}
bool nvramSaveAt(const void* data, uint16_t len, uint16_t addr) {
  return nvram::saveFrameAt(data, len, addr);
}
bool nvramLoadAtMost(void* data, uint16_t max_len, uint16_t& stored_len, uint16_t addr) {
  return nvram::loadFrameAtMost(data, max_len, stored_len, addr);
}

uint8_t flashReadByte(const void* addr) { return *static_cast<const uint8_t*>(addr); }
void flashRead(void* dst, const void* src, uint16_t len) { memcpy(dst, src, len); }

}  // namespace hal

namespace hal {
namespace nvram {
uint8_t readByte(uint16_t addr) { return mock::eeprom()[addr]; }
void writeByte(uint16_t addr, uint8_t value) { mock::eeprom()[addr] = value; }
}  // namespace nvram
}  // namespace hal
