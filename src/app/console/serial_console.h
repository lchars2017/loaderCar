/**
 * @file src/app/console/serial_console.h
 * @brief 串口调试指令源。
 * @details
 * 通过 HAL 的串口接口收发，不直接依赖 Serial。每条命令占一行，不区分大小写：
 *
 *   start | stop | halt | reset          启动任务、减速停车、急停、复位故障
 *   state                               查询当前状态和错误码
 *   motor <左> <右>                     手动设置电机输出（千分比），500 ms 内没有新指令就自动停车
 *   move straight <距离mm> <速度mm/s>   后退时距离为负数
 *   move turn <角度0.1°> <角速度°/s>
 *   joint <编号> <角度0.1°>             调节单个关节
 *   pose <编号>                         转到预设姿态
 *   seq scoop | seq dump                单独执行铲取或卸货序列
 *   params                              逐行列出配置项：编号 名称 当前值
 *   get <配置项>   set <配置项> <值>   save
 *   log on | log bin | log off          文字遥测、二进制遥测、关闭
 *   tasks                               各个周期任务的执行时间
 *   calib                               重新校准陀螺仪零偏（小车必须静止；state 命令的第 6 行
 *                                       输出两路超声波的相对角、俯仰角、横滚角和航向来源）
 *   help
 *
 * 手动命令只在待命状态下有效。输出不阻塞：缓冲区放不下的一行直接丢弃。
 */
#pragma once

#include <stdint.h>

#include "app/robot_api.h"
#include "hal/hal.h"

/** @brief 串口调试指令源：解析命令行并发送遥测。 */
class SerialConsole {
 public:
  /**
   * @brief 构造串口调试接口。
   * @param[in] port 串口。
   * @param[in] api 调度接口。
   */
  SerialConsole(hal::SerialPort& port, RobotApi& api) : port_(port), api_(api) {}

  /**
   * @brief 初始化并打印欢迎信息。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void begin(uint32_t now_ms);

  /**
   * @brief 由调度器每 10 ms 调用一次：接收和解析命令、发送遥测。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void update(uint32_t now_ms);

  // 二进制遥测帧。tools/telemetry.py 按这个格式解析。
  //   [0xA5][0x5A][长度=31][数据][CRC-8]
  // 数据：t_ms(u32) v(i16) omega(i16) range(u16) quality(u8) joints[4](i16)
  //       x_mm(i32) y_mm(i32) heading_deg10(i16) state(u8) fault(u8)
  static const uint8_t kBinaryPayload = 31; ///< 二进制遥测的数据长度
  static const uint8_t kBinaryFrame = kBinaryPayload + 4; ///< 二进制遥测的整帧长度
  static const uint8_t kBinaryEventFrame = 7;
  static const uint8_t kStateLines = 6;
  static const uint8_t kHelpLines = 5;  ///< help 命令输出的行数  ///< state 命令输出的行数  ///< 二进制事件帧的整帧长度

  /**
   * @brief 计算 CRC-8。
   * @param[in] data 数据缓冲区。
   * @param[in] len 数据长度，单位字节。
   * @return 计算出的 CRC。
   * @note 多项式 0x07，初始值 0。
   */
  static uint8_t crc8(const uint8_t* data, uint8_t len);

 private:
/** @brief 遥测的输出方式。 */
  enum class LogMode : uint8_t { Off, Text, Binary };

  /**
   * @brief 解析并执行 buffer 中的一行命令。
   */
  void handleLine();

  /**
   * @brief 以控制台的身份发出一条调试指令，并把结果报告给用户。
   * @param[in] type 指令类型。
   * @param[in] a 第一个参数。
   * @param[in] b 第二个参数。
   * @param[in] c 第三个参数。
   * @param[in] d 第四个参数。
   * @return 指令被接受时返回 true。
   */
  bool send(CmdType type, int32_t a = 0, int32_t b = 0, int32_t c = 0, int32_t d = 0);

  /**
   * @brief 把一行输出写入串口。
   * @param[in] text 以 0 结尾的字符串。
   * @note 缓冲区放不下时丢弃这一行，不等待。
   */
  void emit(const char* text);

  /**
   * @brief 输出「标签 + 整数」。
   * @param[in] label 标签文本。
   * @param[in] value 整数值。
   * @param[in] newline true 时追加换行并写入串口，false 时只输出到内部缓冲。
   */
  void emitValue(const char* label, int32_t value, bool newline);

  /**
   * @brief 输出一个配置项。
   * @param[in] index 配置项编号。
   * @note 逐行输出，避免塞满发送缓冲区。
   */
  void emitParam(uint8_t index);

  /**
   * @brief 输出一个周期任务的统计。
   * @param[in] index 任务编号。
   */
  void emitTask(uint8_t index);
  /**
   * @brief 输出 state 命令的一行状态。
   * @param[in] index 行号，0～kStateLines-1。
   */
  void emitStateLine(uint8_t index);
  /**
   * @brief 输出 help 命令的一行。
   * @param[in] index 行号，0～kHelpLines-1。
   */
  void emitHelpLine(uint8_t index);

  /**
   * @brief 发送一帧二进制遥测。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void sendBinaryTelemetry(uint32_t now_ms);

  /**
   * @brief 发送一行文字遥测。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void sendTextTelemetry(uint32_t now_ms);

  /**
   * @brief 取走事件队列中的全部事件并发送到串口。
   * @note 事件队列没有人取用时会溢出并报告故障，所以每个周期都必须调用。
   *       文字模式和关闭遥测时发送文本行 `event <名称> <参数>`；
   *       二进制模式发送事件帧 [0xA5][0x5B][3][事件][参数低字节][参数高字节][CRC]，
   *       CRC 覆盖长度和数据三个字节之后的全部内容。缓冲区放不下时丢弃，不等待。
   */
  void sendEvents();

  hal::SerialPort& port_;
  RobotApi& api_;

  char line_[40];
  uint8_t line_len_ = 0;

  LogMode log_mode_ = LogMode::Off;
  uint32_t last_log_ms_ = 0;

/** @brief 正在逐行输出的多行内容。 */
  enum class Listing : uint8_t { None, Params, Tasks, State, Help };
  Listing listing_ = Listing::None;
  uint8_t list_index_ = 0; ///< 下一个要输出的编号
};