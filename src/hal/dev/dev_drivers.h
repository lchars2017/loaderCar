/**
 * @file src/hal/dev/dev_drivers.h
 * @brief 设备驱动的具体实现。
 * @details
 * 只有 main.cpp（装配整车的地方）使用这些类，上层只使用 hal.h 中的抽象接口。
 *
 * 硬件变化时只改动这里和配置表中的「硬件 IO」：
 *   * 电机驱动型号更换       → 替换 L298nMotor
 *   * 超声波接口变化         → 新写一个 hal::RangeSensor 的实现类
 *   * 引脚调整               → 修改 config/config_table.h
 */
#pragma once

#include <Arduino.h>
#include <Servo.h>

#include "hal/hal.h"

/**
 * @brief L298N 的一个通道：ENA（或 ENB）输入 PWM 调速，IN1、IN2 控制方向。
 * @details
 * 真值表：IN1 为高、IN2 为低时正转；IN1 为低、IN2 为高时反转；
 *         两者都为高时电机两端短接（制动）；EN 为低时自由滑行。
 *
 * 驱动对外只区分「前进」和「后退」。电机正负极接线方向不同时，
 * 用 invert 抵消，上层不需要关心接线方向。
 */
class L298nMotor : public hal::DcMotor {
 public:
  /**
   * @brief 构造一个 L298N 电机通道。
   * @param[in] pin_en 使能引脚（ENA/ENB），需要 PWM 输出。
   * @param[in] pin_in1 方向引脚 IN1。
   * @param[in] pin_in2 方向引脚 IN2。
   * @param[in] invert true 表示接线方向相反，输出取反。
   */
  L298nMotor(uint8_t pin_en, uint8_t pin_in1, uint8_t pin_in2, bool invert)
      : pin_en_(pin_en), pin_in1_(pin_in1), pin_in2_(pin_in2), invert_(invert) {}

  /**
   * @brief 配置引脚为输出，并把输出设为 0。
   */
  void begin() override;

  /**
   * @brief 设置电机输出。
   * @param[in] per_mille 输出千分比，范围 -1000～1000，超出时被限制。
   */
  void setPower(int16_t per_mille) override;

  /**
   * @brief 电机两端短接，立即停转。
   */
  void brake() override;

 private:
  uint8_t pin_en_;
  uint8_t pin_in1_;
  uint8_t pin_in2_;
  bool invert_;
};

/**
 * @brief 用 Arduino 的 Servo 库产生脉宽的舵机。
 * @details
 * 不使用 write(angle)，因为它的角度和脉宽对应关系是标称值，和实际舵机不一致。
 * 角度与脉宽的换算由料斗控制用配置表中的标定值完成，这里只输出脉宽。
 * 发生故障时不调用 detach()，舵机保持最后的脉宽。
 */
class ServoPwm : public hal::PwmServo {
 public:
  /**
   * @brief 构造一个舵机通道。
   * @param[in] pin 信号引脚。
   * @param[in] min_us attach() 时允许的最小脉宽，单位 µs。
   * @param[in] max_us attach() 时允许的最大脉宽，单位 µs。
   */
  ServoPwm(uint8_t pin, uint16_t min_us, uint16_t max_us)
      : pin_(pin), min_us_(min_us), max_us_(max_us) {}

  /**
   * @brief 开始输出脉冲，并立即输出初始脉宽。
   * @param[in] home_us 初始脉宽，单位 µs。
   */
  void begin(uint16_t home_us) override;

  /**
   * @brief 输出指定脉宽。
   * @param[in] pulse_us 脉宽，单位 µs；未初始化时忽略。
   */
  void writeUs(uint16_t pulse_us) override;

 private:
  Servo servo_;
  uint8_t pin_;
  uint16_t min_us_;
  uint16_t max_us_;
  bool attached_ = false;
};

/**
 * @brief HC-SR04 类超声波传感器：Trig 接输出引脚，Echo 接有引脚变化中断的引脚。
 * @details
 * 不使用 pulseIn()：没有回波时它会阻塞几十毫秒，期间控制循环和其他中断都会受影响。
 * Echo 的上升沿和下降沿用引脚变化中断计时，中断服务程序只记录时间。
 * 每个 HcSr04Range 对象各自保存触发时刻和回波状态，最多可以同时使用 4 个实例。
 * 发出触发后 60 ms 内没有回波，记为「无回波」样本。
 *
 * @warning Echo 必须接有引脚变化中断的引脚（D10～D13、D50～D53、D14、D15、A8～A15）。
 *          接在没有中断功能的引脚（例如 A0～A7、D26～D37）上时，这个传感器始终返回无回波。
 * @note 两个传感器同时使用时必须交替触发，这件事由上层的探测接口负责。
 */
class HcSr04Range : public hal::RangeSensor {
 public:
  /**
   * @brief 构造一个超声波传感器。
   * @param[in] pin_trig 触发引脚。
   * @param[in] pin_echo 回波引脚，必须是有引脚变化中断的引脚。
   */
  HcSr04Range(uint8_t pin_trig, uint8_t pin_echo);

  /** @brief 配置引脚，并打开 Echo 的引脚变化中断。 */
  void begin() override;

  /** @brief 发起一次测量，不等待回波。 */
  void trigger() override;

  /**
   * @brief 取走一条新结果。
   * @param[out] s 读出的样本。
   * @return 没有新结果时返回 false；触发后 60 ms 内没有回波时返回无回波样本。
   */
  bool pop(hal::RangeSample& s) override;

  /** @brief 处理所有已登记的传感器的 Echo 电平变化，由引脚变化中断服务程序调用。 */
  static void onPinChange();

 private:
  HcSr04Range(const HcSr04Range&);             // 不能复制
  HcSr04Range& operator=(const HcSr04Range&);  // 不能赋值

  /**
   * @brief 处理本传感器的 Echo 电平变化。
   * @param[in] level Echo 引脚当前的电平。
   */
  void onEdge(bool level);

  uint8_t pin_trig_;
  uint8_t pin_echo_;
  uint8_t echo_port_;  // Echo 引脚所在的端口
  uint8_t echo_mask_;  // Echo 引脚在端口中的位
  bool supported_;     // Echo 引脚是否有引脚变化中断

  volatile bool active_;      ///< 已经触发，等待结果
  volatile bool got_rise_;    ///< 已经看到上升沿
  volatile bool timed_out_;   ///< 已经超时，迟到的回波丢弃
  volatile bool has_result_;  ///< 有一个还没有取走的结果
  volatile uint32_t rise_us_;
  volatile uint32_t trigger_us_;
  volatile uint16_t echo_us_;
  volatile uint8_t status_;

  static HcSr04Range* s_registry[4];  ///< 已经登记的传感器
  static uint8_t s_count;             ///< 已登记的传感器个数
};

// ---------------------------------------------------------------------------
// MPU6050 六轴姿态传感器（I2C）
// ---------------------------------------------------------------------------
/**
 * @brief MPU6050 姿态传感器，第一版用轮询读取，不使用 INT 引脚。
 * @details
 * 量程：陀螺仪 ±250 °/s（每个最低位是 1/131 °/s），加速度计 ±2 g（每个最低位是 1/16384 g）。
 * 读取时会短暂占用 I2C 总线（400 kHz 下读取 14 个字节约 0.5 ms），所以不要读取得太频繁。
 * 传感器不在位、接线错误或者总线卡住时，read() 返回 false，由上层降级处理。
 */
class Mpu6050 : public hal::Imu {
 public:
  /**
   * @brief 构造一个 MPU6050 驱动。
   * @param[in] address 7 位 I2C 地址，AD0 接地时是 0x68。
   */
  explicit Mpu6050(uint8_t address) : address_(address), ready_(false) {}

  /**
   * @brief 初始化 I2C 总线和传感器，并检查传感器是否有应答。
   * @note Mega 2560 的 I2C 固定使用 D20（SDA）和 D21（SCL）。
   */
  void begin() override;

  /**
   * @brief 读取一次角速度和加速度。
   * @param[out] s 读出的采样。
   * @return 读取成功时返回 true；传感器不在位或者读取失败时返回 false。
   */
  bool read(hal::ImuSample& s) override;

  /** @brief 传感器在 begin() 时是否有应答。 */
  bool ready() const { return ready_; }

 private:
  /** @brief 向寄存器写入一个字节。 @param[in] reg 寄存器地址。 @param[in] value 要写入的值。 */
  void writeRegister(uint8_t reg, uint8_t value);
  /** @brief 读取一个寄存器。 @param[in] reg 寄存器地址。 @return 寄存器的值；读取失败时返回 -1。 */
  int readRegister(uint8_t reg);

  uint8_t address_;
  bool ready_;
};

/**
 * @brief 正交编码器：A 相、B 相接数字引脚，用中断计数，最多可以同时使用 4 个。
 * @details
 * 两种接法都支持，由 A 相引脚决定：
 *   * A 相接外部中断引脚（Mega 2560 上是 D2、D3、D18、D19）：A 相每次变化时中断，
 *     结合 B 相电平计数。
 *   * A 相接有引脚变化中断的引脚（A0～A15、D14、D15、D50～D53）：A、B 两相的
 *     每次变化都中断，四倍频计数。
 * 注意 ATmega2560 的 D26～D37 没有中断功能，不能接编码器。
 */
class WheelEncoder : public hal::Encoder {
 public:
  /**
   * @brief 构造一个编码器。
   * @param[in] pin_a A 相引脚。
   * @param[in] pin_b B 相引脚。
   * @param[in] invert true 表示计数方向与前进方向相反，计数取反。
   */
  WheelEncoder(uint8_t pin_a, uint8_t pin_b, bool invert) : pin_a_(pin_a), pin_b_(pin_b), invert_(invert) {}

  /**
   * @brief 配置引脚、读取初始状态并打开中断。
   */
  void begin() override;

  /**
   * @brief 读取计数。
   * @return 从 begin() 以来的带方向计数。
   */
  int32_t read() override;

  /**
   * @brief 重新读取所有编码器的状态并更新计数。
   * @note 由中断服务程序调用。
   */
  static void onSignal();

 private:
  uint8_t pin_a_;
  uint8_t pin_b_;
  bool invert_;
  volatile uint8_t* in_a_;
  volatile uint8_t* in_b_;
  uint8_t mask_a_;
  uint8_t mask_b_;
  volatile uint8_t state_;
  volatile int32_t count_;
};

/**
 * @brief Arduino 硬件串口。
 * @details 收发都不阻塞：发送时只写入缓冲区能放下的部分。
 */
class HardwareSerialPort : public hal::SerialPort {
 public:
  /**
   * @brief 包装一个 Arduino HardwareSerial 对象。
   * @param[in] serial 串口对象，例如 Serial。
   */
  explicit HardwareSerialPort(HardwareSerial& serial) : serial_(serial) {}

  /**
   * @brief 初始化串口。
   * @param[in] baud 波特率。
   */
  void begin(uint32_t baud) override { serial_.begin(baud); }

  /**
   * @brief 读取一个字节。
   * @return 读到的字节；没有数据时返回 -1。
   */
  int read() override { return serial_.read(); }

  /**
   * @brief 写入若干字节。
   * @param[in] data 数据缓冲区。
   * @param[in] len 要写入的字节数。
   * @return 实际接受的字节数。
   */
  uint8_t write(const uint8_t* data, uint8_t len) override {
    return static_cast<uint8_t>(serial_.write(data, len));
  }

  /**
   * @brief 查询发送缓冲区的剩余空间。
   * @return 还能写入的字节数，最大 255。
   */
  uint8_t writeFree() override {
    int n = serial_.availableForWrite();
    return static_cast<uint8_t>(n > 255 ? 255 : n);
  }

 private:
  HardwareSerial& serial_;
};