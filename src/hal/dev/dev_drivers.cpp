/**
 * @file src/hal/dev/dev_drivers.cpp
 * @brief 设备驱动的具体实现：TB6612 电机、舵机、超声波、编码器和硬件串口。
 * @details
 * 本文件包含 Arduino.h 并直接操作引脚和中断，只由 main.cpp 和硬件相关代码使用。
 */
#include <Wire.h>

#include "hal/dev/dev_drivers.h"

#include <string.h>

namespace {

// 超声波：发出触发后等待回波的时间（µs）
const uint32_t kEchoTimeoutUs = 60000UL;

// 正交编码器的四倍频计数表：下标是「上一个状态 << 2 | 当前状态」，状态是 A 相 << 1 | B 相。
// 两位同时变化是非法状态，不计数。
const int8_t kQuadTable[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

// 正在使用的编码器，最多 4 个
WheelEncoder* g_encoders[4];
uint8_t g_encoder_count = 0;

}  // namespace

// ---------------------------------------------------------------------------
// Tb6612Motor
// ---------------------------------------------------------------------------
void Tb6612Motor::begin() {
  pinMode(pin_pwm_, OUTPUT);
  pinMode(pin_in1_, OUTPUT);
  pinMode(pin_in2_, OUTPUT);
  // 四个通道共用 STBY，重复配置同一个引脚不会互相干扰
  pinMode(pin_stby_, OUTPUT);
  digitalWrite(pin_stby_, HIGH);  // 退出待机
  setPower(0);
}

void Tb6612Motor::setPower(int16_t per_mille) {
  if (per_mille > 1000) per_mille = 1000;
  if (per_mille < -1000) per_mille = -1000;
  if (invert_) per_mille = static_cast<int16_t>(-per_mille);

  if (per_mille == 0) {
    // IN1、IN2 都为低且 PWM 为 0：输出关断，电机自由滑行
    digitalWrite(pin_in1_, LOW);
    digitalWrite(pin_in2_, LOW);
    analogWrite(pin_pwm_, 0);
    return;
  }
  digitalWrite(pin_in1_, per_mille > 0 ? HIGH : LOW);
  digitalWrite(pin_in2_, per_mille < 0 ? HIGH : LOW);
  // 千分比换算成 0～255 的占空比
  uint16_t duty = static_cast<uint16_t>(per_mille > 0 ? per_mille : -per_mille);
  analogWrite(pin_pwm_, static_cast<uint8_t>((duty * 255 + 500) / 1000));
}

void Tb6612Motor::brake() {
  // IN1、IN2 都为高：电机两端短接，立即停转。TB6612 的短路制动与 PWM 电平无关，
  // 这里仍把占空比拉满，避免不同模块对真值表的实现有差异。
  digitalWrite(pin_in1_, HIGH);
  digitalWrite(pin_in2_, HIGH);
  analogWrite(pin_pwm_, 255);
}

// ---------------------------------------------------------------------------
// MotorPair：同侧前后两个通道共用一路输出
// ---------------------------------------------------------------------------
void MotorPair::begin() {
  front_.begin();
  rear_.begin();
}

void MotorPair::setPower(int16_t per_mille) {
  front_.setPower(per_mille);
  rear_.setPower(per_mille);
}

void MotorPair::brake() {
  front_.brake();
  rear_.brake();
}

bool MotorPair::setWheelPower(uint8_t index, int16_t per_mille) {
  if (index == 0) {
    front_.setPower(per_mille);
    return true;
  }
  if (index == 1) {
    rear_.setPower(per_mille);
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// ServoPwm
// ---------------------------------------------------------------------------
void ServoPwm::begin(uint16_t home_us) {
  // 先 attach()，紧接着输出初始位的脉宽，避免舵机在上电瞬间转向极限位置
  servo_.attach(pin_, min_us_, max_us_);
  attached_ = true;
  servo_.writeMicroseconds(home_us);
}

void ServoPwm::writeUs(uint16_t pulse_us) {
  if (!attached_) return;
  // 【临时调试】打印最终写 PWM 时刻，对比命令发送处时间戳以定位调度延迟
  Serial.print(F("DBG.pwm_us="));
  Serial.println(micros());
  servo_.writeMicroseconds(pulse_us);
}

// ---------------------------------------------------------------------------
// HcSr04Range
// ---------------------------------------------------------------------------
HcSr04Range* HcSr04Range::s_registry[4];
uint8_t HcSr04Range::s_count = 0;

HcSr04Range::HcSr04Range(uint8_t pin_trig, uint8_t pin_echo)
    : pin_trig_(pin_trig),
      pin_echo_(pin_echo),
      echo_port_(0),
      echo_mask_(0),
      supported_(false),
      active_(false),
      got_rise_(false),
      timed_out_(false),
      has_result_(false),
      rise_us_(0),
      trigger_us_(0),
      echo_us_(0),
      status_(0) {}

void HcSr04Range::begin() {
  pinMode(pin_trig_, OUTPUT);
  digitalWrite(pin_trig_, LOW);
  pinMode(pin_echo_, INPUT);

  // Echo 引脚必须有引脚变化中断。没有中断功能的端口对应的寄存器地址是 0，
  // 直接写入会破坏寄存器文件，所以先检查。
  volatile uint8_t* mask_register = digitalPinToPCMSK(pin_echo_);
  volatile uint8_t* control_register = digitalPinToPCICR(pin_echo_);
  supported_ = mask_register != 0 && control_register != 0;
  if (!supported_) return;

  echo_port_ = digitalPinToPort(pin_echo_);
  echo_mask_ = digitalPinToBitMask(pin_echo_);

  uint8_t saved = SREG;
  cli();
  if (s_count < 4) s_registry[s_count++] = this;
  SREG = saved;

  // 掩码中只设置 Echo 这一位，所以 Trig 引脚上的电平变化不会引起中断
  *mask_register |= echo_mask_;
  *control_register |= _BV(digitalPinToPCICRbit(pin_echo_));
}

void HcSr04Range::trigger() {
  // Trig 引脚输出一个 10 µs 的高电平。这一步只阻塞 10 µs。
  uint8_t saved = SREG;
  cli();
  has_result_ = false;
  got_rise_ = false;
  timed_out_ = false;
  active_ = true;
  SREG = saved;

  if (supported_) {
    digitalWrite(pin_trig_, HIGH);
    delayMicroseconds(10);
    digitalWrite(pin_trig_, LOW);
  }
  trigger_us_ = micros();
}

void HcSr04Range::onEdge(bool level) {
  // 只记录时间，不做耗时的工作
  uint32_t now = micros();
  if (level) {
    rise_us_ = now;
    got_rise_ = true;
  } else if (got_rise_) {
    got_rise_ = false;
    uint32_t width = now - rise_us_;
    if (width <= 65535UL && !timed_out_) {
      echo_us_ = static_cast<uint16_t>(width);
      status_ = hal::RangeOk;
      has_result_ = true;
    }
  }
}

void HcSr04Range::onPinChange() {
  // 任意一个传感器的 Echo 变化时，重新读取所有传感器的电平
  for (uint8_t i = 0; i < s_count; ++i) {
    HcSr04Range& e = *s_registry[i];
    e.onEdge((*portInputRegister(e.echo_port_) & e.echo_mask_) != 0);
  }
}

bool HcSr04Range::pop(hal::RangeSample& s) {
  // 读取中断服务程序写入的变量时关中断
  uint8_t saved = SREG;
  cli();
  bool has_result = has_result_;
  uint16_t echo_us = echo_us_;
  uint8_t status = status_;
  bool active = active_;
  uint32_t trigger_us = trigger_us_;
  if (has_result) has_result_ = false;
  SREG = saved;

  if (has_result) {
    active_ = false;
    s.t_us = trigger_us + echo_us;
    s.echo_us = echo_us;
    s.status = status;
    return true;
  }
  if (!active) return false;

  uint32_t now = micros();
  // 时间差用无符号数相减计算
  if (now - trigger_us < kEchoTimeoutUs) return false;

  // 60 ms 内没有回波：记为「无回波」样本。之后迟到的回波丢弃。
  cli();
  active_ = false;
  timed_out_ = true;
  got_rise_ = false;
  SREG = saved;
  s.t_us = now;
  s.echo_us = 0;
  s.status = hal::RangeNoEcho;
  return true;
}

// ---------------------------------------------------------------------------
// Mpu6050
// ---------------------------------------------------------------------------
namespace {

// 寄存器地址
const uint8_t kRegSampleRateDiv = 0x19;  // 采样率分频
const uint8_t kRegConfig = 0x1A;         // 低通滤波和外部帧同步
const uint8_t kRegGyroConfig = 0x1B;     // 陀螺仪量程
const uint8_t kRegAccelConfig = 0x1C;    // 加速度计量程
const uint8_t kRegDataStart = 0x3B;      // 加速度 x 高字节（依次是加速度 6、温度 2、陀螺仪 6）
const uint8_t kRegPowerManagement = 0x6B;
const uint8_t kRegWhoAmI = 0x75;

// 量程：陀螺仪 ±250 °/s，加速度计 ±2 g
const uint8_t kGyroRange250Dps = 0x00;
const uint8_t kAccelRange2G = 0x00;

// 换算系数：陀螺仪 1 °/s = 17.453 mrad/s，每个最低位是 1/131 °/s → 0.13323 mrad/s
//           加速度计每个最低位是 1/16384 g = 1000/16384 mg
int16_t rawToMradS(int16_t raw) { return static_cast<int16_t>((static_cast<int32_t>(raw) * 13323) / 100000); }

int16_t rawToMg(int16_t raw) { return static_cast<int16_t>((static_cast<int32_t>(raw) * 125) / 2048); }

}  // namespace

void Mpu6050::writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address_);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

int Mpu6050::readRegister(uint8_t reg) {
  Wire.beginTransmission(address_);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(address_, static_cast<uint8_t>(1), static_cast<uint8_t>(true)) != 1) return -1;
  return Wire.read();
}

void Mpu6050::begin() {
  Wire.begin();  // Mega 2560 上固定是 D20（SDA）、D21（SCL）
  // 用较高的总线速率，缩短每次读取时占用的时间
  Wire.setClock(400000UL);
#if defined(WIRE_HAS_END) && defined(TWBR)
  // 总线卡住时不要一直等待：超时之后本次读取按失败处理
  Wire.setWireTimeout(3000, true);
#endif

  ready_ = false;
  // 传感器不在位时不应答（读回负值）；MPU-6050 的 WHO_AM_I 是 0x68，MPU-6500 是 0x70，
  // 两者六轴、寄存器兼容，按同样方式读取。
  int identity = readRegister(kRegWhoAmI);
  if (identity != 0x68 && identity != 0x70) return;

  writeRegister(kRegPowerManagement, 0x01);  // 唤醒，选择 x 轴陀螺仪作为时钟源
  writeRegister(kRegSampleRateDiv, 0x07);    // 采样率 1 kHz / (1 + 7) = 125 Hz
  writeRegister(kRegConfig, 0x03);           // 低通滤波带宽 44 Hz
  writeRegister(kRegGyroConfig, kGyroRange250Dps);
  writeRegister(kRegAccelConfig, kAccelRange2G);
  ready_ = true;
}

bool Mpu6050::read(hal::ImuSample& s) {
  if (!ready_) return false;
  Wire.beginTransmission(address_);
  Wire.write(kRegDataStart);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address_, static_cast<uint8_t>(14), static_cast<uint8_t>(true)) != 14) return false;

  uint8_t raw[14];
  for (uint8_t i = 0; i < 14; ++i) raw[i] = Wire.read();
  s.t_us = micros();
  for (uint8_t axis = 0; axis < 3; ++axis) {
    int16_t accel_raw = static_cast<int16_t>((static_cast<uint16_t>(raw[2 * axis]) << 8) | raw[2 * axis + 1]);
    int16_t gyro_raw = static_cast<int16_t>((static_cast<uint16_t>(raw[8 + 2 * axis]) << 8) | raw[9 + 2 * axis]);
    s.accel_mg[axis] = rawToMg(accel_raw);
    s.gyro_mrad_s[axis] = rawToMradS(gyro_raw);
  }
  return true;
}

// ---------------------------------------------------------------------------
// WheelEncoder
// ---------------------------------------------------------------------------
/**
 * @brief 外部中断入口：转发给 WheelEncoder::onSignal()。
 */
void wheelEncoderIsr();

void WheelEncoder::begin() {
  pinMode(pin_a_, INPUT_PULLUP);  // 编码器信号线上没有上拉电阻时使用内部上拉
  pinMode(pin_b_, INPUT_PULLUP);

  in_a_ = portInputRegister(digitalPinToPort(pin_a_));
  in_b_ = portInputRegister(digitalPinToPort(pin_b_));
  mask_a_ = digitalPinToBitMask(pin_a_);
  mask_b_ = digitalPinToBitMask(pin_b_);

  uint8_t saved = SREG;
  cli();
  state_ = static_cast<uint8_t>(((*in_a_ & mask_a_) ? 2 : 0) | ((*in_b_ & mask_b_) ? 1 : 0));
  if (g_encoder_count < 4) g_encoders[g_encoder_count++] = this;
  SREG = saved;

  int8_t irq = digitalPinToInterrupt(pin_a_);
  if (irq >= 0) {
    // 外部中断：只监听 A 相的变化
    attachInterrupt(irq, wheelEncoderIsr, CHANGE);
  } else {
    // 引脚变化中断：监听 A、B 两相的变化
    *digitalPinToPCMSK(pin_a_) |= mask_a_;
    *digitalPinToPCICR(pin_a_) |= _BV(digitalPinToPCICRbit(pin_a_));
    *digitalPinToPCMSK(pin_b_) |= mask_b_;
    *digitalPinToPCICR(pin_b_) |= _BV(digitalPinToPCICRbit(pin_b_));
  }
}

int32_t WheelEncoder::read() {
  uint8_t saved = SREG;
  cli();
  int32_t value = count_;
  SREG = saved;
  return value;
}

void WheelEncoder::onSignal() {
  // 任意一个编码器的信号发生变化时，重新读取所有编码器的状态。
  // 读两个端口、查一次表，耗时在十几微秒以内。
  for (uint8_t i = 0; i < g_encoder_count; ++i) {
    WheelEncoder& e = *g_encoders[i];
    uint8_t state = static_cast<uint8_t>(((*e.in_a_ & e.mask_a_) ? 2 : 0) | ((*e.in_b_ & e.mask_b_) ? 1 : 0));
    int8_t delta = kQuadTable[(e.state_ << 2) | state];
    e.state_ = state;
    e.count_ += e.invert_ ? static_cast<int8_t>(-delta) : delta;
  }
}

void wheelEncoderIsr() { WheelEncoder::onSignal(); }

// 引脚变化中断的服务程序。Mega 2560 有 3 组，每一组都可能接编码器或者超声波的 Echo：
//   PCINT0 组是 PORTB（D10～D13、D50～D53）
//   PCINT1 组是 PORTJ（D14、D15）
//   PCINT2 组是 PORTK（A8～A15）
ISR(PCINT0_vect) {
  WheelEncoder::onSignal();
  HcSr04Range::onPinChange();
}
ISR(PCINT1_vect) {
  WheelEncoder::onSignal();
  HcSr04Range::onPinChange();
}
ISR(PCINT2_vect) {
  WheelEncoder::onSignal();
  HcSr04Range::onPinChange();
}
