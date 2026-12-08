/**
 * @file src/app/console/serial_console.cpp
 * @brief 串口调试实现：命令行解析、配置项和任务统计输出、文字和二进制遥测。
 */
#include "app/console/serial_console.h"

#include <math.h>
#include <string.h>

#include "config/config.h"
#include "osa/osa.h"

namespace {

const uint32_t kBinaryPeriodMs = 20;  // 二进制遥测：每 20 ms 一帧
const uint32_t kTextPeriodMs = 200;   // 文字遥测：每 200 ms 一行
const uint8_t kMaxTokens = 5;

const char* const kRejectReason[] = {
    "",              // None
    "busy",          // Busy
    "fault active",  // FaultActive
    "not owner",     // NotOwner
    "external control disabled",
    "interlock: arm is not in travel pose",
    "interlock: vehicle is moving",
    "bad argument",
    "bad state",
    "sequence active",
};
const uint8_t kRejectReasonCount = sizeof(kRejectReason) / sizeof(kRejectReason[0]);

const float kPi = 3.14159265f;

/**
 * @brief 把字符串中的大写字母转换为小写。
 * @param[in,out] s 以 0 结尾的字符串。
 */
void lower(char* s) {
  for (; *s != 0; ++s) {
    if (*s >= 'A' && *s <= 'Z') *s = static_cast<char>(*s + ('a' - 'A'));
  }
}

/**
 * @brief 把字符串转换成整数。
 * @param[in] s 以 0 结尾的字符串，可以带正负号。
 * @param[out] out 转换结果。
 * @return 格式不合法或数值超出内部范围时返回 false。
 */
bool toInt(const char* s, int32_t& out) {
  bool negative = false;
  if (*s == '-') {
    negative = true;
    ++s;
  } else if (*s == '+') {
    ++s;
  }
  if (*s < '0' || *s > '9') return false;
  int32_t v = 0;
  while (*s >= '0' && *s <= '9') {
    v = v * 10 + (*s - '0');
    if (v > 1000000L) return false;  // 超出参数的范围
    ++s;
  }
  if (*s != 0) return false;
  out = negative ? -v : v;
  return true;
}

// 行缓冲区的大小。行尾固定为 "\r\n"，所以内容最多 61 个字符。
const uint8_t kLineMax = 64;

/**
 * @brief 把文本追加到行缓冲区。
 * @param[out] buf 行缓冲区。
 * @param[in,out] n 当前长度，函数返回时更新为追加后的长度。
 * @param[in] text 要追加的以 0 结尾的字符串。
 * @note 最多追加到 kLineMax - 3，给换行符留出空间。
 */
void appendText(char* buf, uint8_t& n, const char* text) {
  while (*text != 0 && n < kLineMax - 3) buf[n++] = *text++;
}

/**
 * @brief 把整数追加到行缓冲区。
 * @param[out] buf 行缓冲区。
 * @param[in,out] n 当前长度，函数返回时更新为追加后的长度。
 * @param[in] value 要追加的整数。
 */
void appendInt(char* buf, uint8_t& n, int32_t value) {
  if (value < 0) {
    appendText(buf, n, "-");
    value = static_cast<int32_t>(0UL - static_cast<uint32_t>(value));
  }
  char digits[10];
  uint8_t d = 0;
  do {
    digits[d++] = static_cast<char>('0' + value % 10);
    value /= 10;
  } while (value > 0);
  while (d > 0) {
    if (n >= kLineMax - 3) break;
    buf[n++] = digits[--d];
  }
}

/**
 * @brief 补上 "\r\n" 并把这一行写入串口。
 * @param[in] port 串口。
 * @param[in,out] buf 行缓冲区。
 * @param[in,out] n 当前长度，函数返回时更新为包含换行符的长度。
 * @note 缓冲区放不下时丢弃这一行，不等待。
 */
void finishLine(hal::SerialPort& port, char* buf, uint8_t n) {
  appendText(buf, n, "\r\n");
  buf[n] = 0;
  // 缓冲区放不下时丢弃这一行，不等待
  if (port.writeFree() >= n) port.write(reinterpret_cast<const uint8_t*>(buf), n);
}

/**
 * @brief 读取命令的后两个参数。
 * @param[in] tok 分词结果。
 * @param[in] count 分词数量。
 * @param[out] a 第一个整数参数。
 * @param[out] b 第二个整数参数。
 * @return 参数存在且都是合法整数时返回 true。
 */
bool readTwoArgs(char** tok, uint8_t count, int32_t& a, int32_t& b) {
  return count >= 3 && toInt(tok[1], a) && toInt(tok[2], b);
}

/**
 * @brief 以小端序写入 16 位无符号整数。
 * @param[out] p 目标缓冲区，至少 2 字节。
 * @param[in] v 要写入的值。
 */
void putU16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v);
  p[1] = static_cast<uint8_t>(v >> 8);
}

/**
 * @brief 以小端序写入 16 位有符号整数。
 * @param[out] p 目标缓冲区，至少 2 字节。
 * @param[in] v 要写入的值。
 */
void putI16(uint8_t* p, int16_t v) { putU16(p, static_cast<uint16_t>(v)); }

/**
 * @brief 以小端序写入 32 位无符号整数。
 * @param[out] p 目标缓冲区，至少 4 字节。
 * @param[in] v 要写入的值。
 */
void putU32(uint8_t* p, uint32_t v) {
  putU16(p, static_cast<uint16_t>(v));
  putU16(p + 2, static_cast<uint16_t>(v >> 16));
}

}  // namespace

uint8_t SerialConsole::crc8(const uint8_t* data, uint8_t len) {
  uint8_t crc = 0;
  for (uint8_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (uint8_t b = 0; b < 8; ++b) {
      crc = static_cast<uint8_t>((crc & 0x80) ? (crc << 1) ^ 0x07 : crc << 1);
    }
  }
  return crc;
}

void SerialConsole::begin(uint32_t now_ms) {
  line_len_ = 0;
  log_mode_ = LogMode::Off;
  last_log_ms_ = now_ms;
  listing_ = Listing::None;
  emit("loaderCar ready. Type 'help' for commands.");
}

// ---------------------------------------------------------------------------
// 输出
// ---------------------------------------------------------------------------
void SerialConsole::emit(const char* text) {
  uint8_t len = static_cast<uint8_t>(strlen(text));
  if (len == 0 || port_.writeFree() < len) return;  // 缓冲区放不下：丢弃，不等待
  port_.write(reinterpret_cast<const uint8_t*>(text), len);
}

void SerialConsole::emitValue(const char* label, int32_t value, bool newline) {
  char buf[64];
  uint8_t n = 0;
  appendText(buf, n, label);
  appendInt(buf, n, value);
  if (newline) {
    finishLine(port_, buf, n);
  } else {
    buf[n] = 0;
    emit(buf);
  }
}

void SerialConsole::emitParam(uint8_t index) {
  char name[cfg::kNameMaxLen];
  cfg::name(index, name, sizeof(name));
  char buf[64];
  uint8_t n = 0;
  appendInt(buf, n, index);
  appendText(buf, n, " ");
  appendText(buf, n, name);
  appendText(buf, n, " ");
  appendInt(buf, n, cfg::get(index));
  finishLine(port_, buf, n);
}

void SerialConsole::emitTask(uint8_t index) {
  osa::TaskStats s;
  if (!osa::taskStats(index, s)) return;
  char out[64];
  uint8_t n = 0;
  appendText(out, n, "task ");
  appendInt(out, n, index);
  appendText(out, n, " period_ms=");
  appendInt(out, n, s.period_ms);
  appendText(out, n, " budget_us=");
  appendInt(out, n, s.budget_us);
  appendText(out, n, " last_us=");
  appendInt(out, n, static_cast<int32_t>(s.last_us));
  appendText(out, n, " max_us=");
  appendInt(out, n, static_cast<int32_t>(s.max_us));
  appendText(out, n, " overruns=");
  appendInt(out, n, s.overruns);
  finishLine(port_, out, n);
}

void SerialConsole::sendBinaryTelemetry(uint32_t now_ms) {
  RobotStatus st = api_.status();
  uint8_t f[kBinaryFrame];
  f[0] = 0xA5;
  f[1] = 0x5A;
  f[2] = kBinaryPayload;
  uint8_t* p = f + 3;
  putU32(p, now_ms);
  putI16(p + 4, st.v_mm_s);
  putI16(p + 6, st.omega_mrad_s);
  putU16(p + 8, st.range.mm);
  p[10] = static_cast<uint8_t>(st.range.quality);
  for (uint8_t j = 0; j < 4; ++j) putI16(p + 11 + 2 * j, st.joints[j]);
  putU32(p + 19, static_cast<uint32_t>(static_cast<int32_t>(st.pose.x_mm)));
  putU32(p + 23, static_cast<uint32_t>(static_cast<int32_t>(st.pose.y_mm)));
  // 朝向：弧度换算成 0.1°，折算到 (-1800, 1800]
  float heading = st.pose.theta_rad * (1800.0f / kPi);
  heading -= 3600.0f * floorf((heading + 1800.0f) / 3600.0f);
  putI16(p + 27, static_cast<int16_t>(heading));
  p[29] = static_cast<uint8_t>(st.state);
  p[30] = static_cast<uint8_t>(st.fault);
  f[kBinaryFrame - 1] = crc8(f + 2, kBinaryPayload + 1);

  // 发送缓冲区放不下一整帧时跳过这一帧，不等待
  if (port_.writeFree() >= kBinaryFrame) port_.write(f, kBinaryFrame);
}

void SerialConsole::sendTextTelemetry(uint32_t now_ms) {
  (void)now_ms;
  RobotStatus st = api_.status();
  char buf[64];
  uint8_t n = 0;
  appendText(buf, n, "state=");
  appendText(buf, n, MissionStateMachine::name(st.state));
  appendText(buf, n, " v=");
  appendInt(buf, n, st.v_mm_s);
  appendText(buf, n, " range=");
  appendInt(buf, n, st.range.mm);
  appendText(buf, n, " q=");
  appendInt(buf, n, static_cast<int32_t>(st.range.quality));
  finishLine(port_, buf, n);

  n = 0;
  appendText(buf, n, "joints=");
  for (uint8_t j = 0; j < 4; ++j) {
    if (j > 0) appendText(buf, n, ",");
    appendInt(buf, n, st.joints[j]);
  }
  appendText(buf, n, " x=");
  appendInt(buf, n, static_cast<int32_t>(st.pose.x_mm));
  appendText(buf, n, " y=");
  appendInt(buf, n, static_cast<int32_t>(st.pose.y_mm));
  finishLine(port_, buf, n);
}

// ---------------------------------------------------------------------------
// 命令
// ---------------------------------------------------------------------------
bool SerialConsole::send(CmdType type, int32_t a, int32_t b, int32_t c, int32_t d) {
  Command cmd = {type, CmdSource::Console, {a, b, c, d}};
  CommandResult result = {false, RejectReason::None};
  bool ok = api_.command(cmd, result);
  if (ok) {
    emit("ok\r\n");
    return true;
  }
  char out[64];
  uint8_t n = 0;
  uint8_t r = static_cast<uint8_t>(result.reason);
  appendText(out, n, "rejected: ");
  appendText(out, n, r < kRejectReasonCount ? kRejectReason[r] : "");
  finishLine(port_, out, n);
  return false;
}

void SerialConsole::handleLine() {
  // 复制一份再切分成单词
  char buf[40];
  strncpy(buf, line_, sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = 0;
  char* tok[kMaxTokens];
  uint8_t count = 0;
  for (char* p = buf; *p != 0 && count < kMaxTokens;) {
    while (*p == ' ' || *p == '\t') ++p;
    if (*p == 0) break;
    tok[count++] = p;
    while (*p != 0 && *p != ' ' && *p != '\t') ++p;
    if (*p != 0) *p++ = 0;
  }
  if (count == 0) return;
  lower(tok[0]);
  listing_ = Listing::None;  // 新命令中止正在进行的列表

  int32_t a = 0;
  int32_t b = 0;

  if (strcmp(tok[0], "help") == 0) {
    // 帮助占 5 行，每个周期输出一行
    listing_ = Listing::Help;
    list_index_ = 0;
  } else if (strcmp(tok[0], "start") == 0) {
    send(CmdType::StartMission);
  } else if (strcmp(tok[0], "stop") == 0) {
    send(CmdType::StopMotion);
  } else if (strcmp(tok[0], "halt") == 0) {
    send(CmdType::Halt);
  } else if (strcmp(tok[0], "reset") == 0) {
    send(CmdType::ResetFault);

  } else if (strcmp(tok[0], "state") == 0) {
    // 状态占 5 行，每个周期输出一行，避免塞满发送缓冲区
    listing_ = Listing::State;
    list_index_ = 0;
  } else if (strcmp(tok[0], "motor") == 0) {
    if (count < 3 || !toInt(tok[1], a) || !toInt(tok[2], b)) {
      emit("usage: motor <left> <right>   (per mille, -1000..1000)");
    } else {
      send(CmdType::SetMotorOutput, a, b);
    }

  } else if (strcmp(tok[0], "move") == 0 && count >= 2) {
    lower(tok[1]);
    // 数值从第 3 个单词开始（第 2 个单词是 straight 或 turn）
    if (strcmp(tok[1], "straight") == 0) {
      if (count >= 4 && toInt(tok[2], a) && toInt(tok[3], b)) send(CmdType::DriveStraight, a, b);
      else emit("usage: move straight <mm> <mm/s>");
    } else if (strcmp(tok[1], "turn") == 0) {
      if (count >= 4 && toInt(tok[2], a) && toInt(tok[3], b)) send(CmdType::TurnInPlace, a, b);
      else emit("usage: move turn <0.1deg> <deg/s>");
    } else {
      emit("usage: move straight|turn ...");
    }

  } else if (strcmp(tok[0], "joint") == 0) {
    // 调节单个关节，其他关节保持当前角度
    if (readTwoArgs(tok, count, a, b) && a >= 0 && a < 4) {
      send(CmdType::BucketMoveCustom, a == 0 ? b : kArgKeep, a == 1 ? b : kArgKeep, a == 2 ? b : kArgKeep,
           a == 3 ? b : kArgKeep);
    } else {
      emit("usage: joint <0..3> <0.1deg>");
    }
  } else if (strcmp(tok[0], "pose") == 0) {
    if (count >= 2 && toInt(tok[1], a)) send(CmdType::BucketMoveTo, a);
    else emit("usage: pose <0..6>");

  } else if (strcmp(tok[0], "seq") == 0 && count >= 2) {
    lower(tok[1]);
    if (strcmp(tok[1], "scoop") == 0) send(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Scoop));
    else if (strcmp(tok[1], "dump") == 0) send(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Dump));
    else emit("usage: seq scoop|dump");

  } else if (strcmp(tok[0], "params") == 0) {
    // 配置项有近百个，每个周期输出一行，避免塞满发送缓冲区
    listing_ = Listing::Params;
    list_index_ = 0;
  } else if (strcmp(tok[0], "get") == 0) {
    uint8_t index = 0;
    if (count >= 2 && cfg::find(tok[1], index)) {
      char out[64];
      uint8_t n = 0;
      cfg::name(index, buf, sizeof(buf));
      appendText(out, n, buf);
      appendText(out, n, "=");
      appendInt(out, n, cfg::get(index));
      finishLine(port_, out, n);
    } else {
      emit("unknown parameter");
    }
  } else if (strcmp(tok[0], "set") == 0) {
    uint8_t index = 0;
    if (count >= 3 && cfg::find(tok[1], index) && toInt(tok[2], b)) {
      send(CmdType::SetParam, index, b);
    } else {
      emit("usage: set <name> <value>");
    }
  } else if (strcmp(tok[0], "save") == 0) {
    send(CmdType::SaveParams);

  } else if (strcmp(tok[0], "log") == 0 && count >= 2) {
    lower(tok[1]);
    if (strcmp(tok[1], "on") == 0) log_mode_ = LogMode::Text;
    else if (strcmp(tok[1], "bin") == 0) log_mode_ = LogMode::Binary;
    else if (strcmp(tok[1], "off") == 0) log_mode_ = LogMode::Off;
    else emit("usage: log on|bin|off");
    emit(log_mode_ == LogMode::Text ? "log: text\r\n" : log_mode_ == LogMode::Binary ? "log: binary\r\n"
                                                                   : "log: off\r\n");

  } else if (strcmp(tok[0], "calib") == 0) {
    send(CmdType::CalibrateImu);  // 重新校准陀螺仪零偏，小车必须静止
  } else if (strcmp(tok[0], "tasks") == 0) {
    // 每个周期任务的周期、预算、执行时间、超预算次数，每个周期输出一个任务
    listing_ = Listing::Tasks;
    list_index_ = 0;
  } else {
    emit("unknown command. Type 'help'.");
  }
}

void SerialConsole::emitStateLine(uint8_t index) {
  RobotStatus st = api_.status();
  char out[64];
  uint8_t n = 0;
  switch (index) {
    case 0:
      appendText(out, n, "state=");
      appendText(out, n, MissionStateMachine::name(st.state));
      appendText(out, n, " mode=");
      appendText(out, n, st.mode == ControlMode::Auto         ? "auto"
                           : st.mode == ControlMode::Manual   ? "manual"
                           : st.mode == ControlMode::External ? "external"
                                                             : "none");
      appendText(out, n, " fault=");
      appendInt(out, n, static_cast<int32_t>(st.fault));
      appendText(out, n, " age_ms=");
      appendInt(out, n, static_cast<int32_t>(st.state_age_ms));
      break;
    case 1:
      appendText(out, n, "v_mm_s=");
      appendInt(out, n, st.v_mm_s);
      appendText(out, n, " omega_mrad_s=");
      appendInt(out, n, st.omega_mrad_s);
      break;
    case 2:
      appendText(out, n, "range_mm=");
      appendInt(out, n, st.range.mm);
      appendText(out, n, " quality=");
      appendInt(out, n, static_cast<int32_t>(st.range.quality));
      break;
    case 3:
      appendText(out, n, "move=");
      appendInt(out, n, static_cast<int32_t>(st.move));
      appendText(out, n, " bucket=");
      appendInt(out, n, static_cast<int32_t>(st.bucket));
      break;
    case 4:
      appendText(out, n, "batches=");
      appendInt(out, n, st.batches_done);
      appendText(out, n, "/");
      appendInt(out, n, st.batches_planned);
      appendText(out, n, " mission_ms=");
      appendInt(out, n, static_cast<int32_t>(st.mission_elapsed_ms));
      break;
    default:
      // 两路超声波的相对角、姿态，以及航向角的来源
      appendText(out, n, "angle_deg10=");
      appendInt(out, n, st.angle_valid ? st.angle_deg10 : 0);
      appendText(out, n, " angle_valid=");
      appendInt(out, n, st.angle_valid ? 1 : 0);
      appendText(out, n, " pitch_deg10=");
      appendInt(out, n, st.pitch_deg10);
      appendText(out, n, " roll_deg10=");
      appendInt(out, n, st.roll_deg10);
      appendText(out, n, " imu=");
      appendInt(out, n, st.imu_healthy ? (st.heading_from_imu ? 2 : 1) : 0);
      break;
  }
  finishLine(port_, out, n);
}

void SerialConsole::emitHelpLine(uint8_t index) {
  // 每一行都不超过发送缓冲区的大小（64 字节）
  static const char* const kHelp[kHelpLines] = {
      "start stop halt reset state tasks help",
      "motor <l> <r>   per mille, -1000..1000",
      "move straight <mm> <mm/s> | move turn <0.1deg> <deg/s>",
      "joint <n> <0.1deg> | pose <n> | seq scoop|dump",
      "params | get <name> | set <name> <value> | save | log on|bin|off",
  };
  emit(kHelp[index]);
  emit("\r\n");
}

void SerialConsole::sendEvents() {
  static const char* const kEventNames[] = {
      "", "STATE", "FAULT", "FAULT_CLEARED", "MISSION_DONE", "MOVE_DONE", "MOVE_FAILED",
      "BUCKET_DONE", "BUCKET_FAILED", "LANDMARK", "SEQUENCE_DONE", "PARAMS_SAVED"};
  const uint8_t kEventNameCount = sizeof(kEventNames) / sizeof(kEventNames[0]);

  Event e = Event::None;
  int16_t arg = 0;
  while (api_.getEvent(e, arg)) {
    uint8_t code = static_cast<uint8_t>(e);
    if (log_mode_ == LogMode::Binary) {
      // 事件帧：[0xA5][0x5B][长度=3][事件][参数低字节][参数高字节][CRC]，CRC 覆盖长度和数据
      uint8_t f[7] = {0xA5, 0x5B, 3, code, static_cast<uint8_t>(arg), static_cast<uint8_t>(arg >> 8), 0};
      f[6] = crc8(f + 2, 4);
      if (port_.writeFree() >= sizeof(f)) port_.write(f, sizeof(f));
    } else {
      char out[64];
      uint8_t n = 0;
      appendText(out, n, "event ");
      appendText(out, n, code < kEventNameCount ? kEventNames[code] : "?");
      if (code == static_cast<uint8_t>(Event::StateEntered) && arg <= static_cast<int16_t>(RobotState::Fault)) {
        appendText(out, n, " ");
        appendText(out, n, MissionStateMachine::name(static_cast<RobotState>(arg)));
      } else if (arg != 0) {
        appendText(out, n, " ");
        appendInt(out, n, arg);
      }
      finishLine(port_, out, n);
    }
  }
}

void SerialConsole::update(uint32_t now_ms) {
  // 接收：遇到行结束符就处理一行
  int c;
  while ((c = port_.read()) >= 0) {
    if (c == '\n' || c == '\r') {
      if (line_len_ > 0) {
        line_[line_len_] = 0;
        handleLine();
        line_len_ = 0;
      }
    } else if (line_len_ < sizeof(line_) - 1) {
      line_[line_len_++] = static_cast<char>(c);
    }
  }

  // 正在列出配置项或周期任务：每个周期输出一行
  if (listing_ == Listing::Params) {
    emitParam(list_index_);
    if (++list_index_ >= cfg::kCount) listing_ = Listing::None;
  } else if (listing_ == Listing::Tasks) {
    emitTask(list_index_);
    if (++list_index_ >= osa::taskCount()) listing_ = Listing::None;
  }
  // state 命令：每个周期输出一行状态
  if (listing_ == Listing::State) {
    emitStateLine(list_index_);
    if (++list_index_ >= kStateLines) listing_ = Listing::None;
  }
  // help 命令：每个周期输出一行
  if (listing_ == Listing::Help) {
    emitHelpLine(list_index_);
    if (++list_index_ >= kHelpLines) listing_ = Listing::None;
  }

  // 事件：每个周期都要把事件队列取空。队列没有人取用时会溢出，溢出是一种故障，
  // 所以即使串口缓冲区放不下，事件也要从队列中取走。
  sendEvents();

  // 遥测
  if (log_mode_ == LogMode::Binary) {
    if (now_ms - last_log_ms_ >= kBinaryPeriodMs) {
      last_log_ms_ = now_ms;
      sendBinaryTelemetry(now_ms);
    }
  } else if (log_mode_ == LogMode::Text) {
    if (now_ms - last_log_ms_ >= kTextPeriodMs) {
      last_log_ms_ = now_ms;
      sendTextTelemetry(now_ms);
    }
  }
}
