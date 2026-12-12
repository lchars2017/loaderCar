/**
 * @file src/main.cpp
 * @brief 程序入口：创建具体的设备驱动，装配整车，然后进入调度循环。
 * @details
 * 这个文件是唯一知道具体硬件驱动的地方。引脚都在 config/config_table.h 中定义。
 */
#include <Arduino.h>

#include "app/robot_system.h"
#include "config/config_table.h"
#include "hal/dev/dev_drivers.h"
#include "osa/osa.h"

// ---- 设备 ----
// 底盘：一块 TB6612 四路驱动模块。实测接线：Motor A=右后、B=右前、C=左前、D=左后；
// 下面的对象按实际轮位命名，左侧轮组 = Motor C + D，右侧轮组 = Motor B + A。
// 每路 PWM 调速、两根方向线；四个通道共用同一个 STBY 使能引脚。
static Tb6612Motor motor_lf(PIN_MOTOR_LF_PWM, PIN_MOTOR_LF_IN1, PIN_MOTOR_LF_IN2,
                            PIN_MOTOR_STBY, MOTOR_LF_INVERT != 0);
static Tb6612Motor motor_rf(PIN_MOTOR_RF_PWM, PIN_MOTOR_RF_IN1, PIN_MOTOR_RF_IN2,
                            PIN_MOTOR_STBY, MOTOR_RF_INVERT != 0);
static Tb6612Motor motor_lr(PIN_MOTOR_LR_PWM, PIN_MOTOR_LR_IN1, PIN_MOTOR_LR_IN2,
                            PIN_MOTOR_STBY, MOTOR_LR_INVERT != 0);
static Tb6612Motor motor_rr(PIN_MOTOR_RR_PWM, PIN_MOTOR_RR_IN1, PIN_MOTOR_RR_IN2,
                            PIN_MOTOR_STBY, MOTOR_RR_INVERT != 0);

// 底盘按左右差速控制：左侧输出给左前（Motor C）和左后（Motor D），
// 右侧输出给右前（Motor B）和右后（Motor A）。
static MotorPair left_motor(motor_lf, motor_lr);
static MotorPair right_motor(motor_rf, motor_rr);

// 舵机按关节编号排列：大臂、小臂、铲斗上下、铲斗旋转
static ServoPwm servo_boom(PIN_SERVO_BOOM, SERVO_PULSE_MIN_US_0, SERVO_PULSE_MAX_US_0);
static ServoPwm servo_arm(PIN_SERVO_ARM, SERVO_PULSE_MIN_US_1, SERVO_PULSE_MAX_US_1);
static ServoPwm servo_bucket(PIN_SERVO_BUCKET, SERVO_PULSE_MIN_US_2, SERVO_PULSE_MAX_US_2);
static ServoPwm servo_rotate(PIN_SERVO_ROTATE, SERVO_PULSE_MIN_US_3, SERVO_PULSE_MAX_US_3);
static hal::PwmServo* const kServos[4] = {&servo_boom, &servo_arm, &servo_bucket, &servo_rotate};

static HcSr04Range range_sensor(PIN_RANGE_TRIG, PIN_RANGE_ECHO);      // 超声波 #1（左前）
static HcSr04Range range_sensor2(PIN_RANGE2_TRIG, PIN_RANGE2_ECHO);  // 超声波 #2（右前）

// MPU6050 姿态传感器，I2C 接 D20（SDA）、D21（SCL）
static Mpu6050 imu_sensor(IMU_I2C_ADDR);

// 行走电机的编码器。ENC_INSTALLED 为 0 时不启用它们，里程计改用按指令速度推算。
static WheelEncoder left_encoder(PIN_ENC_LF_A, PIN_ENC_LF_B, ENC_LF_INVERT != 0);
static WheelEncoder right_encoder(PIN_ENC_RF_A, PIN_ENC_RF_B, ENC_RF_INVERT != 0);

// 编码器没接线时传空指针，RobotSystem 会退回到 TimeOdometry
static hal::Encoder* const kLeftEncoder = ENC_INSTALLED ? &left_encoder : 0;
static hal::Encoder* const kRightEncoder = ENC_INSTALLED ? &right_encoder : 0;

// 调试串口使用 D0、D1（USB 串口），不能另作他用
static HardwareSerialPort debug_port(Serial);


/**
 * @brief Arduino 上电入口：装配整车并初始化。
 * @note 由 Arduino 框架调用一次。
 */
void setup() {
  // TB6612 上电先进入待机：复位后方向引脚是高阻，若模块 STBY 被上拉，
  // 轮子可能在初始化完成前抖动。硬件上还建议在 STBY 与 GND 之间加 10 kΩ 下拉。
  hal::pinConfig(PIN_MOTOR_STBY, hal::PinOutput);
  hal::pinWrite(PIN_MOTOR_STBY, false);

  HalDevices devices = {left_motor, right_motor, kServos, range_sensor, range_sensor2, &imu_sensor,
                        kLeftEncoder, kRightEncoder, &debug_port};

  // RobotSystem 的对象很大，必须静态分配
  static RobotSystem system(devices);

#if ENC_INSTALLED
  // 编码器的引脚变化中断要在上电初始化之前打开，这样第一个计数就不会丢失
  left_encoder.begin();
  right_encoder.begin();
#endif

  // 启动模式跳线：上电只读一次。低电平（跳线短地）= 运行模式，悬空（内部上拉）= 调试模式。
  hal::pinConfig(PIN_BOOT_MODE, hal::PinInputPullup);
  const bool run_mode = !hal::pinRead(PIN_BOOT_MODE);

  system.init(millis(), run_mode);
}

/**
 * @brief Arduino 主循环：执行到期的周期任务。
 * @note 每个任务都必须及时返回。
 */
void loop() {
  // 调度循环：到期就执行对应的任务。每个任务都必须及时返回。
  osa::taskRunOnce();
}
