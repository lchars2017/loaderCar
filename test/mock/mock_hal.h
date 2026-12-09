/**
 * @file test/mock/mock_hal.h
 * @brief HAL 的模拟实现，接口与 hal/hal.h 相同。
 * @details
 *   * 模拟电机记录收到的指令
 *   * 模拟舵机记录收到的脉宽
 *   * 模拟测距传感器按回调给出的距离返回样本
 *   * 模拟编码器的计数由测试代码直接设置
 *   * 模拟串口：测试代码写入待接收的数据，发送的数据被记录下来
 *   * 时钟由测试代码推进（虚拟时钟）
 *   * 模拟 EEPROM 是一段内存，测试代码可以破坏其中的内容
 */
#pragma once

#include <stdint.h>
#include <string>
#include <vector>

#include "hal/hal.h"

namespace mock {

// ---- 时钟 ----
/**
 * @brief 读取虚拟时钟。
 * @return 当前时刻，单位 µs。
 */
uint32_t nowUs();

/**
 * @brief 设置虚拟时钟。
 * @param[in] t 新的时刻，单位 µs。
 */
void setTimeUs(uint32_t t);

/**
 * @brief 推进虚拟时钟。
 * @param[in] us 推进的时长，单位 µs。
 */
void advanceUs(uint32_t us);

/**
 * @brief 推进虚拟时钟。
 * @param[in] ms 推进的时长，单位 ms。
 */
inline void advanceMs(uint32_t ms) { advanceUs(ms * 1000UL); }

// ---- 电机 ----
/** @brief 模拟电机：记录收到的输出和调用次数。 */
struct Motor : public hal::DcMotor {
  int16_t power = 0;      // 最近一次的输出
  int16_t maxPower = 0;   // 输出的最大绝对值
  uint32_t writes = 0;    // setPower 的调用次数
  bool braked = false;
  bool begun = false;

  void begin() override { begun = true; }
  /** @brief 记录电机输出。 @param[in] per_mille 输出，千分比。 */
  void setPower(int16_t per_mille) override {
    power = per_mille;
    if (per_mille < 0) per_mille = static_cast<int16_t>(-per_mille);
    if (per_mille > maxPower) maxPower = per_mille;
    ++writes;
  }
  void brake() override { braked = true; power = 0; }
};

// ---- 舵机 ----
/** @brief 模拟舵机：记录初始脉宽和最近一次脉宽。 */
struct Servo : public hal::PwmServo {
  bool begun = false;
  uint16_t homeUs = 0;
  uint16_t lastUs = 0;
  uint32_t writes = 0;
  /** @brief 记录初始脉宽。 @param[in] home_us 初始脉宽，µs。 */
  void begin(uint16_t home_us) override {
    begun = true;
    homeUs = home_us;
    lastUs = home_us;
  }
  /** @brief 记录最近一次的脉宽。 @param[in] us 脉宽，µs。 */
  void writeUs(uint16_t us) override {
    lastUs = us;
    ++writes;
  }
};

// ---- 测距传感器 ----
/**
 * @brief 模拟测距传感器。
 * @details 每次触发时调用 distance 回调得到距离（mm），负数表示没有回波。
 */
struct RangeSensor : public hal::RangeSensor {
  double (*distance)() = 0;   // 当前距离
  uint32_t echoDelayUs = 1000;  // 回波到达之前的延时
  uint32_t lostAfterEcho = 0;   // 大于 0：经过这么多次测量之后不再返回回波
  uint32_t triggers = 0;
  bool hang = false;      // 模拟驱动故障：触发之后一直不返回结果
  bool begun = false;

  /** @brief 标记已初始化。 */
  void begin() override { begun = true; }
  /** @brief 发起一次模拟测量，回波在 echoDelayUs 之后到达。 */
  void trigger() override;
  /**
   * @brief 取走一条模拟结果。
   * @param[out] s 读出的样本。
   * @return 没有新结果时返回 false。
   */
  bool pop(hal::RangeSample& s) override;

 private:
  bool pending = false;     // 已经安排了一个回波
  bool awaiting = false;    // 已经触发，等待结果
  uint32_t lastTriggerUs = 0;
  uint32_t dueUs = 0;
  hal::RangeSample sample = {0, 0, 0};
};

// ---- 姿态传感器（MPU6050） ----
/** @brief 模拟的姿态传感器。每次读取时调用 fetch 得到一个采样。 */
struct Imu : public hal::Imu {
  bool (*fetch)(hal::ImuSample& s) = 0;  // 产生一个采样；返回 false 表示读取失败
  bool begun = false;
  uint32_t reads = 0;  // read() 被调用的次数

  void begin() override { begun = true; }
  /** @brief 调用 fetch 产生一个采样。 @param[out] s 采样。 @return fetch 返回 true 时为 true。 */
  bool read(hal::ImuSample& s) override {
    ++reads;
    return fetch != 0 && fetch(s);
  }
};

// ---- 编码器 ----
/** @brief 模拟编码器：计数由测试代码直接设置。 */
struct Encoder : public hal::Encoder {
  int32_t ticks = 0;
  bool begun = false;
  void begin() override { begun = true; }
  int32_t read() override { return ticks; }
};

// ---- 串口 ----
/** @brief 模拟串口：待接收的数据由测试代码写入，发送的数据被记录下来。 */
struct SerialPort : public hal::SerialPort {
  std::string rx;  // 待接收的数据
  std::string tx;  // 已经发送的数据
  uint32_t baud = 0;
  uint8_t freeBytes = 64;  // 发送缓冲区的剩余空间，测试代码可以调小

  void begin(uint32_t b) override { baud = b; }
  /** @brief 从待接收的数据中取出一个字节。 @return 字节的值；没有数据时返回 -1。 */
  int read() override {
    if (rx.empty()) return -1;
    int c = static_cast<unsigned char>(rx[0]);
    rx.erase(0, 1);
    return c;
  }
  /** @brief 把数据记入发送缓冲区，最多接受 writeFree() 字节。 @param[in] data 数据。 @param[in] len 字节数。 @return 接受的字节数。 */
  uint8_t write(const uint8_t* data, uint8_t len) override {
    uint8_t n = len < freeBytes ? len : freeBytes;
    tx.append(reinterpret_cast<const char*>(data), n);
    freeBytes = static_cast<uint8_t>(freeBytes - n);
    return n;
  }
  uint8_t writeFree() override { return freeBytes; }
  /** @brief 模拟串口把缓冲区中的数据发送出去：恢复缓冲区空间。 */
  void drain() { freeBytes = 64; }
};

// ---- 模拟 EEPROM ----
const uint16_t kEepromSize = 4096; ///< 模拟 EEPROM 的字节数，与 ATmega2560 一致

/**
 * @brief 访问模拟 EEPROM。
 * @return 指向 kEepromSize 字节存储区的指针。
 */
uint8_t* eeprom();

/**
 * @brief 把模拟 EEPROM 恢复为 0xFF（从未写过的状态）。
 */
void eepromErase();

// ---- GPIO 与 MCU 诊断 ----
/**
 * @brief 把所有模拟引脚恢复为输入、低电平。
 */
void gpioReset();

/**
 * @brief 读取模拟引脚的配置模式。
 * @param[in] pin 引脚编号。
 * @return 引脚模式；编号越界时返回 hal::PinInput。
 */
hal::PinMode gpioMode(uint8_t pin);

/**
 * @brief 读取模拟引脚的电平。
 * @param[in] pin 引脚编号。
 * @return 高电平时返回 true；编号越界时返回 false。
 */
bool gpioLevel(uint8_t pin);

/**
 * @brief 设置 hal::freeRam() 的返回值。
 * @param[in] bytes 空闲 RAM，单位字节。
 */
void setFreeRam(uint16_t bytes);

/**
 * @brief 设置 hal::resetReason() 的返回值。
 * @param[in] reason 复位原因。
 */
void setResetReason(hal::ResetReason reason);

}  // namespace mock
