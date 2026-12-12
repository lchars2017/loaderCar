/**
 * @file src/app/console/serial_console.h
 * @brief 串口调试 Shell：交互式命令行、外设调试、参数测试和遥测。
 * @details
 * 通过 HAL 的串口接口收发，不直接依赖 Serial。每条命令占一行，不区分大小写：
 *
 *   start | stop | halt | reset          启动任务、减速停车、急停、复位故障
 *   state                               查询当前状态和错误码（6 行）
 *   info                                固件版本、运行时间、空闲 RAM、复位原因
 *   tasks                               各个周期任务的执行时间
 *   motor <左> <右> [ms]                手动电机输出（千分比），超时自动停车
 *   wheel <轮子> <千分比> [ms]          单轮调试（0 右后、1 右前、2 左前、3 左后；也可用 lf/rf/lr/rr）
 *   move straight <距离mm> <速度mm/s>
 *   move turn <角度0.1°> <角速度°/s>
 *   move arc <角度0.1°> <半径mm> <速度mm/s>
 *   move openloop <车速mm/s> <角速度mrad/s> [ms]
 *   joint <编号> <角度0.1°> | pose <编号> | hold
 *   seq scoop | seq dump
 *   pulse <关节> <脉宽µs> [ms]          直接写舵机原始脉宽，超时后解除
 *   enc | range                         编码器原始计数、两路超声波原始回波
 *   pin get <n> | pin <n>               读取引脚电平
 *   pin set <n> <0|1> [ms]              输出电平，超时后恢复输入
 *   pin mode <n> in|up|out [ms]         输入/上拉/输出，输出超时后恢复输入
 *   params [前缀] | param <名称>        列出参数、查看范围/默认值
 *   get <名称> | set <名称> <值> | defaults | save
 *   log on | log bin | log off          文字遥测、二进制遥测、关闭
 *   calib                               重新校准陀螺仪零偏（小车必须静止）
 *   help
 *
 * 交互模式带提示符 `loaderCar> `、回显、退格、命令历史和上下键召回。
 * 只读命令随时可用；直接操作外设的写入命令只在待命、空闲时允许，并带超时。
 * 输出不阻塞：缓冲区放不下的一行直接丢弃。
 */
#pragma once

#include <stdint.h>

#include "app/robot_api.h"
#include "config/config.h"
#include "hal/hal.h"

/** @brief 调试 Shell 可以直接访问的外设，指针可以为空。 */
struct ConsoleDevices {
  /** @brief 构造空设备表。 */
  ConsoleDevices() : left_encoder(0), right_encoder(0), servo(0) {}
  /**
   * @brief 构造设备表。
   * @param[in] left 左编码器，可以为空指针。
   * @param[in] right 右编码器，可以为空指针。
   * @param[in] servos 按关节编号排列的 4 个舵机指针，可以为空指针。
   */
  ConsoleDevices(hal::Encoder* left, hal::Encoder* right, hal::PwmServo* const* servos)
      : left_encoder(left), right_encoder(right), servo(servos) {}

  hal::Encoder* left_encoder;      ///< 左编码器
  hal::Encoder* right_encoder;     ///< 右编码器
  hal::PwmServo* const* servo;     ///< 4 个舵机
};

/** @brief 串口调试 Shell：解析命令行、交互式编辑并发送遥测。 */
class SerialConsole {
 public:
  /**
   * @brief 构造串口调试接口。
   * @param[in] port 串口。
   * @param[in] api 调度接口。
   * @param[in] devices 可以直接访问的调试外设。
   */
  SerialConsole(hal::SerialPort& port, RobotApi& api,
                const ConsoleDevices& devices = ConsoleDevices())
      : port_(port), api_(api), dev_(devices) {}

  /**
   * @brief 初始化并打印欢迎信息。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @param[in] run_mode true 表示运行模式（比赛自动流程）。
   */
  void begin(uint32_t now_ms, bool run_mode = false);

  /**
   * @brief 由调度器每 10 ms 调用一次：接收和解析命令、发送遥测。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void update(uint32_t now_ms);

  /**
   * @brief 打开或关闭交互式编辑（提示符、回显、历史）。
   * @param[in] on true 表示交互模式。
   * @note 自动化测试在初始化前关闭它，以保持逐字节不变的脚本式输出。
   */
  void setInteractive(bool on);

  /**
   * @brief 查询是否处于交互模式。
   * @return 交互模式时返回 true。
   */
  bool interactive() const { return interactive_; }

  // 二进制遥测帧。tools/telemetry.py 按这个格式解析。
  //   [0xA5][0x5A][长度=31][数据][CRC-8]
  // 数据：t_ms(u32) v(i16) omega(i16) range(u16) quality(u8) joints[4](i16)
  //       x_mm(i32) y_mm(i32) heading_deg10(i16) state(u8) fault(u8)
  static const uint8_t kBinaryPayload = 31; ///< 二进制遥测的数据长度
  static const uint8_t kBinaryFrame = kBinaryPayload + 4; ///< 二进制遥测的整帧长度
  static const uint8_t kBinaryEventFrame = 7; ///< 二进制事件帧的整帧长度
  static const uint8_t kStateLines = 7;       ///< state 命令输出的行数
  static const uint8_t kHelpLines = 18;       ///< help 命令输出的行数
  static const uint8_t kRangeLines = 6;       ///< range 命令输出的行数
  static const uint8_t kInfoLines = 4;        ///< info 命令输出的行数
  static const uint8_t kCalLines = 6;         ///< cal status 命令输出的行数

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

  /** @brief 正在逐行输出的多行内容。 */
  enum class Listing : uint8_t { None, Params, Tasks, State, Help, Range, Info, ParamInfo, CalStatus };

  static const uint8_t kHistoryCount = 8;   ///< 命令历史最多保存的条数
  static const uint8_t kHistoryLineLen = 40; ///< 每条历史命令的缓冲区长度

  /**
   * @brief 解析并执行 buffer 中的一行命令。
   */
  void handleLine();

  /**
   * @brief 处理交互模式下的一个输入字节。
   * @param[in] c 字节值。
   */
  void handleInteractiveInput(int c);

  /**
   * @brief 提交交互模式下行缓冲区中的命令。
   */
  void submitInteractiveLine();

  /**
   * @brief 把一条命令加入历史。
   * @param[in] text 以 0 结尾的命令，不含换行符。
   */
  void historyAdd(const char* text);

  /**
   * @brief 在命令历史中上/下浏览。
   * @param[in] direction -1 表示上一条，+1 表示下一条。
   */
  void historyRecall(int8_t direction);

  /**
   * @brief 重绘提示符和当前输入行。
   * @note 二进制遥测模式下不输出。
   */
  void redrawLine();

  /**
   * @brief 输出提示符和当前输入行。
   * @param[in] leading_cr true 时先输出回车，回到行首。
   * @note 缓冲区放不下时保留 prompt_pending_，下个周期重试。
   */
  void emitPromptLine(bool leading_cr);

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
   * @brief 输出一条拒绝原因。
   * @param[in] reason 拒绝原因。
   */
  void emitReject(RejectReason reason);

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
   * @brief 输出一个配置项的详细信息。
   * @param[in] index 行号，0 为当前值，1 为范围和默认值。
   */
  void emitParamInfoLine(uint8_t index);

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
   * @brief 输出 range 命令的一行。
   * @param[in] index 行号，0～kRangeLines-1。
   */
  void emitRangeLine(uint8_t index);

  /**
   * @brief 输出 info 命令的一行。
   * @param[in] index 行号，0～kInfoLines-1。
   */
  void emitInfoLine(uint8_t index);

  /**
   * @brief 输出 cal status 命令的一行。
   * @param[in] index 行号，0～kCalLines-1。
   */
  void emitCalLine(uint8_t index);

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

  /**
   * @brief 处理 pin 系列命令。
   * @param[in] tok 分词结果。
   * @param[in] count 分词数量。
   */
  void handlePinCommand(char** tok, uint8_t count);

  /**
   * @brief 处理 cal 系列命令。
   * @param[in] tok 分词结果。
   * @param[in] count 分词数量。
   */
  void handleCalCommand(char** tok, uint8_t count);

  /**
   * @brief 判断当前是否允许直接写 GPIO。
   * @return 待命、空闲、没有故障时返回 true。
   */
  bool writesAllowed() const;

  /**
   * @brief 判断引脚是否被固件占用。
   * @param[in] pin 引脚编号。
   * @return 被占用或编号越界时返回 true。
   * @note 使用 Mega 的数字引脚号：A0～A1 是 54～55，A8～A13 是 62～67。
   */
  bool isReservedPin(uint8_t pin) const;

  /**
   * @brief 调试引脚超时后恢复为输入。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void restoreDebugPin(uint32_t now_ms);

  /**
   * @brief 判断参数名是否匹配当前前缀过滤条件。
   * @param[in] index 配置项编号。
   * @return 匹配时返回 true。
   */
  bool paramMatchesPrefix(uint8_t index) const;

  hal::SerialPort& port_;
  RobotApi& api_;
  ConsoleDevices dev_;

  bool interactive_ = true;   ///< 是否启用提示符、回显和历史
  uint8_t esc_state_ = 0;     ///< 0 普通、1 ESC、2 CSI
  bool swallow_lf_ = false;   ///< 已经处理过 CR，忽略紧随其后的 LF
  bool prompt_pending_ = false; ///< 需要在空闲时输出提示符
  uint32_t now_ms_ = 0;

  char line_[40];
  uint8_t line_len_ = 0;

  LogMode log_mode_ = LogMode::Off;
  uint32_t last_log_ms_ = 0;

  Listing listing_ = Listing::None;
  uint8_t list_index_ = 0; ///< 下一个要输出的编号

  char history_[kHistoryCount][kHistoryLineLen];
  uint8_t history_count_ = 0;
  uint8_t history_head_ = 0;
  int8_t history_pos_ = -1; ///< -1 表示正在编辑新命令
  char history_saved_[kHistoryLineLen];
  uint8_t history_saved_len_ = 0;

  char params_prefix_[cfg::kNameMaxLen] = {0};
  uint8_t params_prefix_len_ = 0;
  uint8_t param_info_index_ = 0;

  uint8_t pin_debug_pin_ = 0xFF;         ///< 正在调试的引脚，0xFF 表示没有
  uint32_t pin_debug_until_ms_ = 0;      ///< 调试引脚恢复输入的时刻

  hal::ResetReason reset_reason_ = hal::ResetUnknown; ///< 本次启动的复位原因
};