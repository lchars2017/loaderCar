/**
 * @file src/hal/hal.h
 * @brief HAL 提供给上层的全部接口。
 * @details
 * 上层（config/、control/、app/）只使用这个文件中声明的抽象接口和 MCU 服务，
 * 不包含 Arduino.h，也不直接操作寄存器，所以可以在 PC 上编译和测试。
 * 具体的设备驱动在 hal/dev/，MCU 服务在 hal/mcu/，测试用的模拟实现在
 * test/mock/。硬件变化时只改动这些实现和配置表中的「硬件 IO」，接口不变。
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace hal {

// ---------------------------------------------------------------------------
// 超声波样本
// ---------------------------------------------------------------------------
/** @brief 一次测距的结果状态。 */
enum RangeStatus : uint8_t {
  RangeOk = 0,     ///< 收到回波
  RangeNoEcho = 1, ///< 发出触发后超时，没有回波
};

/** @brief 一次测距的样本。 */
struct RangeSample {
  uint32_t t_us;    ///< 回波结束（或超时）的时刻
  uint16_t echo_us; ///< 回波脉宽，没有回波时为 0
  uint8_t status;   ///< RangeStatus
};

// ---------------------------------------------------------------------------
// 设备接口
// ---------------------------------------------------------------------------

/** @brief 一路直流电机。 */
class DcMotor {
 public:
  /**
   * @brief 初始化电机，上电后输出为 0。
   */
  virtual void begin() = 0;

  /**
   * @brief 设置电机输出。
   * @param[in] per_mille 输出千分比，范围 -1000～1000；正值为前进方向，
   *            0 为停止（自由滑行）。
   */
  virtual void setPower(int16_t per_mille) = 0;

  /**
   * @brief 电机两端短接，立即停转。
   */
  virtual void brake() = 0;

  /**
   * @brief 单独驱动轮组中的某一轮。
   * @param[in] index 轮组内编号：0 为前轮，1 为后轮。
   * @param[in] per_mille 输出千分比，范围 -1000～1000。
   * @return 支持单轮控制时返回 true；单个电机默认返回 false。
   * @note 只有把多个电机组成一个轮组的实现（如 MotorPair）才需要重写；普通单电机
   *       驱动保持默认实现，避免改动所有既有的电机驱动。
   */
  virtual bool setWheelPower(uint8_t index, int16_t per_mille) {
    (void)index;
    (void)per_mille;
    return false;
  }
};

/** @brief 一个舵机。 */
class PwmServo {
 public:
  /**
   * @brief 开始输出脉冲。
   * @param[in] home_us 初始脉宽，单位 µs；立即输出，避免上电瞬间转向极限位置。
   */
  virtual void begin(uint16_t home_us) = 0;

  /**
   * @brief 输出指定脉宽。
   * @param[in] pulse_us 脉宽，单位 µs。
   */
  virtual void writeUs(uint16_t pulse_us) = 0;
};

/** @brief 一个测距传感器。 */
class RangeSensor {
 public:
  /**
   * @brief 初始化传感器。
   */
  virtual void begin() = 0;

  /**
   * @brief 发起一次测量，不等待回波。
   */
  virtual void trigger() = 0;

  /**
   * @brief 取走一条新结果。
   * @param[out] s 读出的样本。
   * @return 没有新结果时返回 false。
   */
  virtual bool pop(RangeSample& s) = 0;
};

/** @brief 一个正交编码器（A 相、B 相）。 */
class Encoder {
 public:
  /**
   * @brief 初始化编码器，把计数清零。
   */
  virtual void begin() = 0;

  /**
   * @brief 读取计数。
   * @return 从 begin() 以来的计数，带方向。
   */
  virtual int32_t read() = 0;
};

/** @brief 调试串口，收发都不阻塞。 */
class SerialPort {
 public:
  /**
   * @brief 初始化串口。
   * @param[in] baud 波特率。
   */
  virtual void begin(uint32_t baud) = 0;

  /**
   * @brief 读取一个字节。
   * @return 读到的字节（0～255）；没有数据时返回 -1。
   */
  virtual int read() = 0;

  /**
   * @brief 写入若干字节。
   * @param[in] data 数据缓冲区。
   * @param[in] len 要写入的字节数。
   * @return 实际接受的字节数。缓冲区放不下的部分直接丢弃，不等待。
   */
  virtual uint8_t write(const uint8_t* data, uint8_t len) = 0;

  /**
   * @brief 查询发送缓冲区的剩余空间。
   * @return 不等待的情况下还能写入的字节数。
   */
  virtual uint8_t writeFree() = 0;
};

// ---------------------------------------------------------------------------
// 姿态传感器
// ---------------------------------------------------------------------------
/** @brief 一次 IMU 采样。 */
struct ImuSample {
  uint32_t t_us;           // 采样时刻
  int16_t gyro_mrad_s[3];  // 角速度，mrad/s
  int16_t accel_mg[3];     // 比力，mg（静止且水平时 z 轴约为 1000）
};

/**
 * @brief 一个六轴姿态传感器（MPU6050）。
 * @note 加速度计只用于重力方向（俯仰、横滚）和姿态融合，不用于位置积分。
 */
class Imu {
 public:
  virtual void begin() = 0;                 // 配置量程并唤醒
  virtual bool read(ImuSample& s) = 0;      // 读取一次采样，失败时返回 false
};

// ---------------------------------------------------------------------------
// MCU 服务
// ---------------------------------------------------------------------------
/** @brief 引脚模式。 */
enum PinMode : uint8_t { PinInput = 0, PinInputPullup = 1, PinOutput = 2 };

/**
 * @brief 读取系统运行时间。
 * @return 上电以来的毫秒数。
 */
uint32_t millis();

/**
 * @brief 读取系统运行时间。
 * @return 上电以来的微秒数。
 */
uint32_t micros();

/**
 * @brief 配置引脚模式。
 * @param[in] pin 引脚编号。
 * @param[in] mode 引脚模式。
 */
void pinConfig(uint8_t pin, PinMode mode);

/**
 * @brief 设置数字引脚电平。
 * @param[in] pin 引脚编号。
 * @param[in] level true 为高电平，false 为低电平。
 */
void pinWrite(uint8_t pin, bool level);

/**
 * @brief 读取数字引脚电平。
 * @param[in] pin 引脚编号。
 * @return 高电平时返回 true。
 */
bool pinRead(uint8_t pin);

/** @brief 复位原因。 */
enum ResetReason : uint8_t {
  ResetUnknown = 0, ///< 无法判断
  ResetPowerOn,     ///< 上电复位
  ResetExternal,    ///< 外部复位引脚
  ResetBrownOut,    ///< 供电电压过低
  ResetWatchdog,    ///< 看门狗复位
  ResetSoftware,    ///< 软件复位
};

/**
 * @brief 读取空闲 RAM 的大小。
 * @return 堆和栈之间的空闲字节数，单位字节。
 * @note 用于调试内存余量；返回值受调用时刻的栈深度影响。
 */
uint16_t freeRam();

/**
 * @brief 读取本次启动的复位原因。
 * @return 复位原因。
 * @note 上电后第一次调用读取并清除硬件寄存器，之后返回缓存的原因。
 */
ResetReason resetReason();

/**
 * @brief 启用硬件看门狗。
 * @param[in] ms 期望的超时时间，单位 ms；实现取不小于该值的最小一档。
 */
void watchdogEnable(uint16_t ms);

/**
 * @brief 喂看门狗。
 */
void watchdogFeed();

/**
 * @brief 从掉电保存区读取一段数据。
 * @param[out] data 读出数据的缓冲区。
 * @param[in] len 数据长度，单位字节，不超过 1018。
 * @return 校验失败（数据损坏或从未保存过）时返回 false，data 的内容不确定。
 */
bool nvramLoad(void* data, uint16_t len);

/**
 * @brief 向掉电保存区写入一段数据。
 * @param[in] data 数据缓冲区。
 * @param[in] len 数据长度，单位字节，不超过 1018。
 * @return 成功时返回 true。
 */
bool nvramSave(const void* data, uint16_t len);

/**
 * @brief 从掉电保存区的指定地址读取一段数据。
 * @param[out] data 读出数据的缓冲区。
 * @param[in] len 数据长度，单位字节，不超过 1018。
 * @param[in] addr 数据的起始地址。
 * @return 校验失败（数据损坏或从未保存过）时返回 false，data 的内容不确定。
 */
bool nvramLoadAt(void* data, uint16_t len, uint16_t addr);

/**
 * @brief 向掉电保存区的指定地址写入一段数据。
 * @param[in] data 数据缓冲区。
 * @param[in] len 数据长度，单位字节，不超过 1018。
 * @param[in] addr 数据的起始地址。
 * @return 成功时返回 true。
 */
bool nvramSaveAt(const void* data, uint16_t len, uint16_t addr);

/**
 * @brief 从掉电保存区的指定地址读取长度不超过 max_len 的数据。
 * @param[out] data 目标缓冲区，长度至少为 max_len。
 * @param[in] max_len 目标缓冲区的容量，单位字节，不超过 1018。
 * @param[out] stored_len 存储区中记录的实际数据长度，单位字节。
 * @param[in] addr 数据的起始地址。
 * @return 校验失败时返回 false。
 * @note 存储的数据比 max_len 长时只复制前 max_len 字节，stored_len 仍返回真实长度。
 */
bool nvramLoadAtMost(void* data, uint16_t max_len, uint16_t& stored_len, uint16_t addr);

/**
 * @brief 从 Flash 读取一个字节。
 * @param[in] addr Flash 中的地址。
 * @return 读出的字节。
 * @note AVR 上读取 Flash 需要专门的指令，PC 上直接读取。
 */
uint8_t flashReadByte(const void* addr);

/**
 * @brief 从 Flash 读取一段数据。
 * @param[out] dst 目标缓冲区。
 * @param[in] src Flash 中的源地址。
 * @param[in] len 要读取的字节数。
 */
void flashRead(void* dst, const void* src, uint16_t len);

}  // namespace hal