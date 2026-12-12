/**
 * @file src/app/console/serial_console.cpp
 * @brief 串口调试 Shell 实现：交互式行编辑、命令解析、外设调试、参数和遥测。
 */
#include "app/console/serial_console.h"

#include <math.h>
#include <string.h>

#include "config/calib.h"
#include "config/config.h"
#include "osa/osa.h"

namespace {

const uint32_t kBinaryPeriodMs = 20;  // 二进制遥测：每 20 ms 一帧
const uint32_t kTextPeriodMs = 200;   // 文字遥测：每 200 ms 一行
const uint8_t kMaxTokens = 5;

const uint32_t kPeripheralDebugTimeoutMs = 2000; ///< 调试写入的默认超时
const uint8_t kPinMax = 69;                      ///< Mega2560 的最大数字引脚号

const char kPrompt[] = "loaderCar> ";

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
 * @brief 把有符号整数追加到行缓冲区。
 * @param[out] buf 行缓冲区。
 * @param[in,out] n 当前长度，函数返回时更新为追加后的长度。
 * @param[in] value 要追加的整数。
 */
void appendInt(char* buf, uint8_t& n, int32_t value) {
  bool negative = value < 0;
  uint32_t magnitude = negative ? 0UL - static_cast<uint32_t>(value) : static_cast<uint32_t>(value);
  if (negative) appendText(buf, n, "-");
  char digits[10];
  uint8_t d = 0;
  do {
    digits[d++] = static_cast<char>('0' + magnitude % 10);
    magnitude /= 10;
  } while (magnitude > 0);
  while (d > 0) {
    if (n >= kLineMax - 3) break;
    buf[n++] = digits[--d];
  }
}

/**
 * @brief 把无符号整数追加到行缓冲区。
 * @param[out] buf 行缓冲区。
 * @param[in,out] n 当前长度，函数返回时更新为追加后的长度。
 * @param[in] value 要追加的整数，最大 4294967295。
 */
void appendUint(char* buf, uint8_t& n, uint32_t value) {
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

/**
 * @brief 把复位原因转换成文字。
 * @param[in] reason 复位原因。
 * @return 以 0 结尾的名称。
 */
const char* resetReasonName(hal::ResetReason reason) {
  switch (reason) {
    case hal::ResetPowerOn:
      return "power_on";
    case hal::ResetExternal:
      return "external";
    case hal::ResetBrownOut:
      return "brown_out";
    case hal::ResetWatchdog:
      return "watchdog";
    case hal::ResetSoftware:
      return "software";
    default:
      return "unknown";
  }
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

void SerialConsole::setInteractive(bool on) {
  interactive_ = on;
  esc_state_ = 0;
  swallow_lf_ = false;
  prompt_pending_ = false;
}

void SerialConsole::begin(uint32_t now_ms, bool run_mode) {
  now_ms_ = now_ms;
  line_len_ = 0;
  line_[0] = 0;
  esc_state_ = 0;
  swallow_lf_ = false;
  prompt_pending_ = false;
  history_count_ = 0;
  history_head_ = 0;
  history_pos_ = -1;
  history_saved_len_ = 0;
  params_prefix_len_ = 0;
  params_prefix_[0] = 0;
  pin_debug_pin_ = 0xFF;
  log_mode_ = LogMode::Off;
  last_log_ms_ = now_ms;
  listing_ = Listing::None;
  list_index_ = 0;
  reset_reason_ = hal::resetReason();
  emit("loaderCar ready. Type 'help' for commands.");
  if (run_mode) emit(" mode=run");
  else emit(" mode=debug");
  emit("\r\n");
  if (interactive_) {
    emit("\r\n");
    emitPromptLine(false);
  }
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

void SerialConsole::emitReject(RejectReason reason) {
  char out[64];
  uint8_t n = 0;
  uint8_t r = static_cast<uint8_t>(reason);
  appendText(out, n, "rejected: ");
  appendText(out, n, r < kRejectReasonCount ? kRejectReason[r] : "");
  finishLine(port_, out, n);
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

void SerialConsole::emitParamInfoLine(uint8_t index) {
  cfg::ParamInfo info;
  cfg::paramInfo(param_info_index_, info);
  char buf[64];
  uint8_t n = 0;
  if (index == 0) {
    char name[cfg::kNameMaxLen];
    cfg::name(param_info_index_, name, sizeof(name));
    appendText(buf, n, name);
    appendText(buf, n, "=");
    appendInt(buf, n, cfg::get(param_info_index_));
  } else {
    appendText(buf, n, "idx=");
    appendInt(buf, n, param_info_index_);
    appendText(buf, n, " min=");
    appendInt(buf, n, info.lo);
    appendText(buf, n, " max=");
    appendInt(buf, n, info.hi);
    appendText(buf, n, " def=");
    appendInt(buf, n, info.def);
  }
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
  emitReject(result.reason);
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
  int32_t c = 0;

  if (strcmp(tok[0], "help") == 0) {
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
    // 状态占 kStateLines 行，每个周期输出一行，避免塞满发送缓冲区
    listing_ = Listing::State;
    list_index_ = 0;
  } else if (strcmp(tok[0], "info") == 0) {
    listing_ = Listing::Info;
    list_index_ = 0;
  } else if (strcmp(tok[0], "enc") == 0) {
    char out[64];
    uint8_t n = 0;
    appendText(out, n, "enc L=");
    if (dev_.left_encoder != 0) appendInt(out, n, dev_.left_encoder->read());
    else appendText(out, n, "n/a");
    appendText(out, n, " R=");
    if (dev_.right_encoder != 0) appendInt(out, n, dev_.right_encoder->read());
    else appendText(out, n, "n/a");
    finishLine(port_, out, n);
  } else if (strcmp(tok[0], "range") == 0) {
    listing_ = Listing::Range;
    list_index_ = 0;
  } else if (strcmp(tok[0], "pin") == 0) {
    handlePinCommand(tok, count);

  } else if (strcmp(tok[0], "motor") == 0) {
    if (count >= 2) lower(tok[1]);
    // 单侧形式：motor left|right <power> [ms]，只驱动指定一侧，另一侧输出保持 0
    if (count >= 3 && (strcmp(tok[1], "left") == 0 || strcmp(tok[1], "right") == 0) && toInt(tok[2], a)) {
      int32_t timeout = 0;
      if (count >= 4 && !toInt(tok[3], timeout)) {
        emit("usage: motor left|right <power> [ms]");
      } else {
        int16_t lp = strcmp(tok[1], "left") == 0 ? static_cast<int16_t>(a) : 0;
        int16_t rp = strcmp(tok[1], "left") == 0 ? 0 : static_cast<int16_t>(a);
        send(CmdType::SetMotorOutput, lp, rp, timeout);
      }
    } else if (count >= 3 && toInt(tok[1], a) && toInt(tok[2], b)) {
      int32_t timeout = 0;
      if (count >= 4 && !toInt(tok[3], timeout)) {
        emit("usage: motor <left> <right> [ms]");
      } else {
        send(CmdType::SetMotorOutput, a, b, timeout);
      }
    } else {
      emit("usage: motor <l> <r> [ms] | motor left|right <power> [ms]");
    }

  } else if (strcmp(tok[0], "wheel") == 0) {
    // 单轮调试：只驱动一个轮子，其余轮子停止
    if (count >= 3) {
      lower(tok[1]);
      int32_t wheel = -1;
      if (!toInt(tok[1], wheel)) {
        if (strcmp(tok[1], "lf") == 0) wheel = 2;
        else if (strcmp(tok[1], "rf") == 0) wheel = 1;
        else if (strcmp(tok[1], "lr") == 0) wheel = 3;
        else if (strcmp(tok[1], "rr") == 0) wheel = 0;
      }
      if (wheel >= 0 && wheel <= 3 && toInt(tok[2], a)) {
        int32_t timeout = 0;
        if (count >= 4 && !toInt(tok[3], timeout)) {
          emit("usage: wheel <0..3|lf|rf|lr|rr> <power> [ms]");
        } else {
          send(CmdType::SetWheelOutput, wheel, a, timeout);
        }
      } else {
        emit("usage: wheel <0..3|lf|rf|lr|rr> <power> [ms]");
      }
    } else {
      emit("usage: wheel <0..3|lf|rf|lr|rr> <power> [ms]");
    }

  } else if (strcmp(tok[0], "move") == 0 && count >= 2) {
    lower(tok[1]);
    // 数值从第 3 个单词开始（第 2 个单词是子命令）
    if (strcmp(tok[1], "straight") == 0) {
      if (count >= 4 && toInt(tok[2], a) && toInt(tok[3], b)) send(CmdType::DriveStraight, a, b);
      else emit("usage: move straight <mm> <mm/s>");
    } else if (strcmp(tok[1], "turn") == 0) {
      if (count >= 4 && toInt(tok[2], a) && toInt(tok[3], b)) send(CmdType::TurnInPlace, a, b);
      else emit("usage: move turn <0.1deg> <deg/s>");
    } else if (strcmp(tok[1], "arc") == 0) {
      if (count >= 5 && toInt(tok[2], a) && toInt(tok[3], b) && toInt(tok[4], c)) {
        send(CmdType::DriveArc, a, b, c);
      } else {
        emit("usage: move arc <0.1deg> <radius_mm> <mm/s>");
      }
    } else if (strcmp(tok[1], "openloop") == 0) {
      if (count >= 4 && toInt(tok[2], a) && toInt(tok[3], b)) {
        int32_t timeout = static_cast<int32_t>(kPeripheralDebugTimeoutMs);
        if (count >= 5 && !toInt(tok[4], timeout)) {
          emit("usage: move openloop <v> <omega> [ms]");
        } else {
          if (timeout <= 0) timeout = static_cast<int32_t>(kPeripheralDebugTimeoutMs);
          send(CmdType::DriveOpenLoop, a, b, timeout);
        }
      } else {
        emit("usage: move openloop <v> <omega> [ms]");
      }
    } else {
      emit("usage: move straight|turn|arc|openloop ...");
    }

  } else if (strcmp(tok[0], "align") == 0) {
    // 对平测试：先原地转到与墙面垂直，再前进一段距离，用于验证超声标定结果。
    int32_t dist = 200;
    int32_t speed = 100;
    if (count >= 2 && (!toInt(tok[1], dist) || dist <= 0)) {
      emit("usage: align [dist_mm] [speed_mm/s]");
      return;
    }
    if (count >= 3 && (!toInt(tok[2], speed) || speed <= 0)) {
      emit("usage: align [dist_mm] [speed_mm/s]");
      return;
    }
    send(CmdType::AlignTest, dist, speed);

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
  } else if (strcmp(tok[0], "hold") == 0) {
    send(CmdType::BucketHold);

  } else if (strcmp(tok[0], "pulse") == 0) {
    if (count >= 3 && toInt(tok[1], a) && toInt(tok[2], b)) {
      int32_t timeout = 0;
      if (count >= 4 && !toInt(tok[3], timeout)) {
        emit("usage: pulse <joint> <us> [ms]");
      } else {
        // 【临时调试】打印发送命令时刻，对比最终写 PWM 时刻以验证是否被系统调度拖慢
        char dbg[48];
        uint8_t dn = 0;
        appendText(dbg, dn, "DBG.snd_us=");
        appendUint(dbg, dn, hal::micros());
        finishLine(port_, dbg, dn);
        send(CmdType::SetServoPulse, a, b, timeout);
      }
    } else {
      emit("usage: pulse <joint 0..3> <us 500..2500> [ms]");
    }

  } else if (strcmp(tok[0], "seq") == 0 && count >= 2) {
    lower(tok[1]);
    if (strcmp(tok[1], "scoop") == 0) send(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Scoop));
    else if (strcmp(tok[1], "dump") == 0) send(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Dump));
    else emit("usage: seq scoop|dump");

  } else if (strcmp(tok[0], "params") == 0) {
    // 配置项有近百个，每个周期输出一行，避免塞满发送缓冲区
    if (count >= 2) {
      lower(tok[1]);
      if (strcmp(tok[1], "all") == 0 || strcmp(tok[1], "*") == 0) {
        params_prefix_len_ = 0;
        params_prefix_[0] = 0;
      } else {
        uint8_t len = 0;
        while (tok[1][len] != 0 && len < sizeof(params_prefix_) - 1) {
          params_prefix_[len] = tok[1][len];
          ++len;
        }
        params_prefix_[len] = 0;
        params_prefix_len_ = len;
      }
    } else {
      params_prefix_len_ = 0;
      params_prefix_[0] = 0;
    }
    listing_ = Listing::Params;
    list_index_ = 0;
  } else if (strcmp(tok[0], "param") == 0) {
    uint8_t index = 0;
    if (count >= 2 && cfg::find(tok[1], index)) {
      param_info_index_ = index;
      listing_ = Listing::ParamInfo;
      list_index_ = 0;
    } else {
      emit("unknown parameter");
    }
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
  } else if (strcmp(tok[0], "defaults") == 0) {
    send(CmdType::ResetParams);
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

  } else if (strcmp(tok[0], "cal") == 0) {
    handleCalCommand(tok, count);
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

void SerialConsole::handlePinCommand(char** tok, uint8_t count) {
  int32_t pin = 0;
  bool read_only = false;
  bool write_level = false;
  bool set_level = false;
  int32_t level = 0;
  int32_t timeout = static_cast<int32_t>(kPeripheralDebugTimeoutMs);
  bool set_mode = false;
  hal::PinMode mode = hal::PinInput;

  if (count == 2 && toInt(tok[1], pin)) {
    read_only = true;
  } else if (count >= 3) {
    lower(tok[1]);
    if (strcmp(tok[1], "get") == 0 && count >= 3 && toInt(tok[2], pin)) {
      read_only = true;
    } else if (strcmp(tok[1], "set") == 0 && count >= 4 && toInt(tok[2], pin) && toInt(tok[3], level)) {
      if (level != 0 && level != 1) {
        emit("usage: pin set <n> <0|1> [ms]");
        return;
      }
      set_level = true;
      write_level = level != 0;
      if (count >= 5 && !toInt(tok[4], timeout)) {
        emit("usage: pin set <n> <0|1> [ms]");
        return;
      }
    } else if (strcmp(tok[1], "mode") == 0 && count >= 4 && toInt(tok[2], pin)) {
      lower(tok[3]);
      if (strcmp(tok[3], "in") == 0) {
        mode = hal::PinInput;
        set_mode = true;
      } else if (strcmp(tok[3], "up") == 0 || strcmp(tok[3], "pullup") == 0) {
        mode = hal::PinInputPullup;
        set_mode = true;
      } else if (strcmp(tok[3], "out") == 0) {
        mode = hal::PinOutput;
        set_mode = true;
      } else {
        emit("usage: pin mode <n> in|up|out [ms]");
        return;
      }
      if (count >= 5 && !toInt(tok[4], timeout)) {
        emit("usage: pin mode <n> in|up|out [ms]");
        return;
      }
    } else {
      emit("usage: pin get <n> | pin set <n> <0|1> [ms] | pin mode <n> in|up|out");
      return;
    }
  } else {
    emit("usage: pin get <n> | pin set <n> <0|1> [ms] | pin mode <n> in|up|out");
    return;
  }

  if (pin < 0 || pin > static_cast<int32_t>(kPinMax)) {
    emit("rejected: bad argument");
    return;
  }

  uint8_t p = static_cast<uint8_t>(pin);
  if (read_only) {
    char out[64];
    uint8_t n = 0;
    appendText(out, n, "pin ");
    appendInt(out, n, p);
    appendText(out, n, " = ");
    appendInt(out, n, hal::pinRead(p) ? 1 : 0);
    finishLine(port_, out, n);
    return;
  }

  // 以下都是写入命令
  if (isReservedPin(p)) {
    emit("rejected: reserved pin");
    return;
  }
  if (!writesAllowed()) {
    emitReject(api_.status().fault != ErrorCode::None ? RejectReason::FaultActive : RejectReason::BadState);
    return;
  }
  if (timeout < 100) timeout = 100;
  if (timeout > 10000) timeout = 10000;

  // 同一个时刻只跟踪一个调试引脚；写别的引脚之前先把旧的恢复为输入
  if (pin_debug_pin_ != 0xFF && pin_debug_pin_ != p) {
    hal::pinConfig(pin_debug_pin_, hal::PinInput);
    pin_debug_pin_ = 0xFF;
  }

  if (set_level) {
    hal::pinConfig(p, hal::PinOutput);
    hal::pinWrite(p, write_level);
    pin_debug_pin_ = p;
    pin_debug_until_ms_ = now_ms_ + static_cast<uint32_t>(timeout);
    emit("ok\r\n");
  } else if (set_mode) {
    hal::pinConfig(p, mode);
    if (mode == hal::PinOutput) {
      pin_debug_pin_ = p;
      pin_debug_until_ms_ = now_ms_ + static_cast<uint32_t>(timeout);
    } else {
      if (pin_debug_pin_ == p) pin_debug_pin_ = 0xFF;
    }
    emit("ok\r\n");
  }
}

// ---------------------------------------------------------------------------
// 多行输出
// ---------------------------------------------------------------------------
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
    case 5:
      // 两路超声波的相对角
      appendText(out, n, "angle_deg10=");
      appendInt(out, n, st.angle_valid ? st.angle_deg10 : 0);
      appendText(out, n, " angle_valid=");
      appendInt(out, n, st.angle_valid ? 1 : 0);
      break;
    case 6:
      // 姿态（俯仰、横滚）与航向角的来源
      appendText(out, n, "pitch_deg10=");
      appendInt(out, n, st.pitch_deg10);
      appendText(out, n, " roll_deg10=");
      appendInt(out, n, st.roll_deg10);
      appendText(out, n, " imu=");
      appendInt(out, n, st.imu_healthy ? (st.heading_from_imu ? 2 : 1) : 0);
      break;
    default:
      break;
  }
  finishLine(port_, out, n);
}

void SerialConsole::emitRangeLine(uint8_t index) {
  RobotStatus st = api_.status();
  char out[64];
  uint8_t n = 0;
  switch (index) {
    case 0:
      appendText(out, n, "range L mm=");
      appendInt(out, n, st.range_raw.mm);
      appendText(out, n, " filt=");
      appendInt(out, n, st.range.mm);
      appendText(out, n, " q=");
      appendInt(out, n, static_cast<int32_t>(st.range.quality));
      break;
    case 1:
      appendText(out, n, "range R mm=");
      appendInt(out, n, st.range_right.mm);
      appendText(out, n, " q=");
      appendInt(out, n, static_cast<int32_t>(st.range_right.quality));
      break;
    case 2:
      appendText(out, n, "raw L echo_us=");
      appendInt(out, n, st.range_sample.echo_us);
      appendText(out, n, " status=");
      appendInt(out, n, st.range_sample.status);
      appendText(out, n, " t_us=");
      appendUint(out, n, st.range_sample.t_us);
      appendText(out, n, " valid=");
      appendInt(out, n, st.range_sample_valid ? 1 : 0);
      break;
    case 3:
      appendText(out, n, "raw R echo_us=");
      appendInt(out, n, st.range_sample_right.echo_us);
      appendText(out, n, " status=");
      appendInt(out, n, st.range_sample_right.status);
      appendText(out, n, " t_us=");
      appendUint(out, n, st.range_sample_right.t_us);
      appendText(out, n, " valid=");
      appendInt(out, n, st.range_sample_right_valid ? 1 : 0);
      break;
    case 4:
      appendText(out, n, "samples L=");
      appendUint(out, n, st.range_samples);
      appendText(out, n, " noecho=");
      appendInt(out, n, st.range_no_echo_count);
      appendText(out, n, " health=");
      appendInt(out, n, st.sensor_healthy ? 1 : 0);
      break;
    default:
      appendText(out, n, "samples R=");
      appendUint(out, n, st.range_samples_right);
      appendText(out, n, " noecho=");
      appendInt(out, n, st.range_no_echo_right);
      break;
  }
  finishLine(port_, out, n);
}

void SerialConsole::emitInfoLine(uint8_t index) {
  char out[64];
  uint8_t n = 0;
  if (index == 0) {
    appendText(out, n, "fw=");
    appendText(out, n, FW_VERSION);
    appendText(out, n, " built=");
#if defined(__AVR__)
    appendText(out, n, __DATE__);
    appendText(out, n, " ");
    appendText(out, n, __TIME__);
#else
    appendText(out, n, "host");
#endif
  } else if (index == 1) {
    appendText(out, n, "uptime_ms=");
    appendUint(out, n, now_ms_);
    appendText(out, n, " free_ram=");
    appendUint(out, n, hal::freeRam());
  } else if (index == 2) {
    appendText(out, n, "reset=");
    appendText(out, n, resetReasonName(reset_reason_));
    appendText(out, n, " watchdog=");
#if WATCHDOG_ENABLE
    appendText(out, n, "on");
#else
    appendText(out, n, "off");
#endif
  } else {
    appendText(out, n, "cal_mask=");
    appendUint(out, n, cal::validMask());
    appendText(out, n, " cal_dirty=");
    appendInt(out, n, cal::dirty() ? 1 : 0);
  }
  finishLine(port_, out, n);
}

void SerialConsole::emitCalLine(uint8_t index) {
  char out[64];
  uint8_t n = 0;
  if (index == 0) {
    appendText(out, n, "cal mask=");
    appendUint(out, n, cal::validMask());
    appendText(out, n, " dirty=");
    appendInt(out, n, cal::dirty() ? 1 : 0);
    appendText(out, n, " sess=");
    appendInt(out, n, static_cast<int32_t>(api_.calibrationSession()));
    appendText(out, n, " pts=");
    appendInt(out, n, api_.calibrationPoints());
    appendText(out, n, " prog=");
    appendInt(out, n, api_.calibrationProgress());
  } else if (index == 1) {
    appendText(out, n, "range fwd_l=");
    appendInt(out, n, cal::get(cal::Id::range_l_fwd_mm));
    appendText(out, n, " fwd_r=");
    appendInt(out, n, cal::get(cal::Id::range_r_fwd_mm));
    appendText(out, n, " lat_l=");
    appendInt(out, n, cal::get(cal::Id::range_l_lat_mm));
    appendText(out, n, " lat_r=");
    appendInt(out, n, cal::get(cal::Id::range_r_lat_mm));
  } else if (index == 2) {
    appendText(out, n, "range yaw_l=");
    appendInt(out, n, cal::get(cal::Id::range_l_yaw_deg10));
    appendText(out, n, " yaw_r=");
    appendInt(out, n, cal::get(cal::Id::range_r_yaw_deg10));
    appendText(out, n, " scale_l=");
    appendInt(out, n, cal::get(cal::Id::range_l_scale_pm));
    appendText(out, n, " scale_r=");
    appendInt(out, n, cal::get(cal::Id::range_r_scale_pm));
  } else if (index == 3) {
    appendText(out, n, "imu p0=");
    appendInt(out, n, cal::get(cal::Id::imu_pitch_zero_deg10));
    appendText(out, n, " r0=");
    appendInt(out, n, cal::get(cal::Id::imu_roll_zero_deg10));
    appendText(out, n, " bias=");
    appendInt(out, n, cal::get(cal::Id::imu_gyro_bias_mrad_s));
    appendText(out, n, " scale=");
    appendInt(out, n, cal::get(cal::Id::imu_gyro_scale_pm));
  } else if (index == 4) {
    appendText(out, n, "arm j0=");
    appendInt(out, n, cal::valid(cal::Category::ArmJ0) ? 1 : 0);
    appendText(out, n, " j1=");
    appendInt(out, n, cal::valid(cal::Category::ArmJ1) ? 1 : 0);
    appendText(out, n, " j2=");
    appendInt(out, n, cal::valid(cal::Category::ArmJ2) ? 1 : 0);
    appendText(out, n, " j3=");
    appendInt(out, n, cal::valid(cal::Category::ArmJ3) ? 1 : 0);
    appendText(out, n, " geom=");
    appendInt(out, n, cal::valid(cal::Category::ArmGeom) ? 1 : 0);
    appendText(out, n, " poses=");
    appendInt(out, n, cal::valid(cal::Category::ArmPoses) ? 1 : 0);
    appendText(out, n, " scoop=");
    appendInt(out, n, cal::valid(cal::Category::ArmScoop) ? 1 : 0);
  } else {
    appendText(out, n, "status fwd=");
    appendInt(out, n, cal::valid(cal::Category::RangeForward) ? 1 : 0);
    appendText(out, n, " lat=");
    appendInt(out, n, cal::valid(cal::Category::RangeLateralYaw) ? 1 : 0);
    appendText(out, n, " lvl=");
    appendInt(out, n, cal::valid(cal::Category::ImuLevel) ? 1 : 0);
    appendText(out, n, " gyr=");
    appendInt(out, n, cal::valid(cal::Category::ImuGyro) ? 1 : 0);
    appendText(out, n, " wheel=");
    appendInt(out, n, cal::valid(cal::Category::ChassisScale) ? 1 : 0);
  }
  finishLine(port_, out, n);
}

void SerialConsole::emitHelpLine(uint8_t index) {
  // 每一行都不超过发送缓冲区的大小（64 字节）
  static const char* const kHelp[kHelpLines] = {
      "start stop halt reset state tasks help info",
      "calib   calibrate gyro (vehicle must be still)",
      "motor <l> <r> | motor left|right <p> [ms]",
      "wheel <0..3|lf|rf|lr|rr> <p> [ms]  0=rr 1=rf 2=lf 3=lr",
      "move straight <mm> <mm/s> | move turn <0.1deg> <deg/s>",
      "move arc <0.1deg> <radius_mm> <mm/s>",
      "move openloop <v_mm_s> <omega_mrad_s> [ms]",
      "align [dist_mm] [speed_mm/s]  对平测试：先转正再前进",
      "joint <n> <0.1deg> | pose <n> | hold | seq scoop|dump",
      "pulse <joint> <us> [ms]   raw servo, 500..2500",
      "enc | range   raw encoder counts / ultrasonic",
      "pin get <n> | pin set <n> <0|1> [ms]",
      "pin mode <n> in|up|out   (writes need STANDBY)",
      "params [prefix] | param <name> | get <name>",
      "set <name> <value> | defaults | save",
      "cal status|get|set|save|reset   calibration block",
      "log on|bin|off | debug writes need STANDBY",
      "editing: Up/Down history, Backspace, Ctrl-U/C",
  };
  emit(kHelp[index]);
  emit("\r\n");
}

// ---------------------------------------------------------------------------
// 交互式行编辑
// ---------------------------------------------------------------------------
void SerialConsole::handleInteractiveInput(int c) {
  if (esc_state_ == 1) {
    esc_state_ = 0;
    if (c == '[') {
      esc_state_ = 2;
      return;
    }
    if (c != '\r' && c != '\n') return;  // 其他 Alt 组合键：忽略
  } else if (esc_state_ == 2) {
    if (c == 'A') historyRecall(-1);
    else if (c == 'B') historyRecall(1);
    esc_state_ = 0;
    return;
  }

  if (c == 0x1B) {
    esc_state_ = 1;
    return;
  }
  if (c == '\r') {
    swallow_lf_ = true;
    submitInteractiveLine();
    return;
  }
  if (c == '\n') {
    if (swallow_lf_) {
      swallow_lf_ = false;
      return;
    }
    submitInteractiveLine();
    return;
  }
  if (c == 0x08 || c == 0x7F) {
    if (line_len_ > 0) {
      --line_len_;
      line_[line_len_] = 0;
      if (log_mode_ != LogMode::Binary) emit("\b \b");
    }
    history_pos_ = -1;
    return;
  }
  if (c == 0x15) {  // Ctrl-U：清空当前行
    line_len_ = 0;
    line_[0] = 0;
    history_pos_ = -1;
    if (log_mode_ != LogMode::Binary) redrawLine();
    return;
  }
  if (c == 0x03) {  // Ctrl-C：取消当前行
    line_len_ = 0;
    line_[0] = 0;
    history_pos_ = -1;
    if (log_mode_ != LogMode::Binary) emit("^C\r\n");
    prompt_pending_ = true;
    return;
  }
  if (c >= 0x20 && c <= 0x7E) {
    if (line_len_ < sizeof(line_) - 1) {
      line_[line_len_++] = static_cast<char>(c);
      line_[line_len_] = 0;
      if (log_mode_ != LogMode::Binary) {
        char s[2] = {static_cast<char>(c), 0};
        emit(s);
      }
    }
    history_pos_ = -1;
    return;
  }
  // 其他控制字符和扩展字节忽略
}

void SerialConsole::submitInteractiveLine() {
  if (line_len_ == 0) {
    prompt_pending_ = true;
    return;
  }
  line_[line_len_] = 0;
  if (log_mode_ != LogMode::Binary) emit("\r\n");
  historyAdd(line_);
  handleLine();
  line_len_ = 0;
  line_[0] = 0;
  history_pos_ = -1;
  prompt_pending_ = true;
}

void SerialConsole::historyAdd(const char* text) {
  if (text[0] == 0) return;
  if (history_count_ > 0) {
    uint8_t last = static_cast<uint8_t>((history_head_ + kHistoryCount - 1) % kHistoryCount);
    if (strncmp(history_[last], text, kHistoryLineLen) == 0) return;
  }
  strncpy(history_[history_head_], text, kHistoryLineLen - 1);
  history_[history_head_][kHistoryLineLen - 1] = 0;
  history_head_ = static_cast<uint8_t>((history_head_ + 1) % kHistoryCount);
  if (history_count_ < kHistoryCount) ++history_count_;
}

void SerialConsole::historyRecall(int8_t direction) {
  if (history_count_ == 0) return;
  if (direction < 0) {
    if (history_pos_ == -1) {
      uint8_t n = line_len_ < kHistoryLineLen - 1 ? line_len_ : static_cast<uint8_t>(kHistoryLineLen - 1);
      memcpy(history_saved_, line_, n);
      history_saved_[n] = 0;
      history_saved_len_ = n;
      history_pos_ = 0;
    } else if (history_pos_ < static_cast<int8_t>(history_count_ - 1)) {
      ++history_pos_;
    } else {
      return;
    }
  } else {
    if (history_pos_ == -1) return;
    if (history_pos_ > 0) {
      --history_pos_;
    } else {
      uint8_t n = history_saved_len_;
      memcpy(line_, history_saved_, n);
      line_[n] = 0;
      line_len_ = n;
      history_pos_ = -1;
      redrawLine();
      return;
    }
  }

  int pos = static_cast<int>(history_pos_);
  uint8_t idx = static_cast<uint8_t>((static_cast<int>(history_head_) + kHistoryCount - 1 - pos) % kHistoryCount);
  strncpy(line_, history_[idx], sizeof(line_) - 1);
  line_[sizeof(line_) - 1] = 0;
  line_len_ = static_cast<uint8_t>(strlen(line_));
  redrawLine();
}

void SerialConsole::redrawLine() {
  if (!interactive_ || log_mode_ == LogMode::Binary) return;
  emitPromptLine(true);
}

void SerialConsole::emitPromptLine(bool leading_cr) {
  if (!interactive_ || log_mode_ == LogMode::Binary) {
    prompt_pending_ = false;
    return;
  }
  char buf[64];
  uint8_t n = 0;
  if (leading_cr) appendText(buf, n, "\r");
  appendText(buf, n, kPrompt);
  for (uint8_t i = 0; i < line_len_ && n < kLineMax - 3; ++i) buf[n++] = line_[i];
  appendText(buf, n, "\x1b[K");
  buf[n] = 0;
  if (port_.writeFree() < n) {
    prompt_pending_ = true;
    return;
  }
  port_.write(reinterpret_cast<const uint8_t*>(buf), n);
  prompt_pending_ = false;
}

// ---------------------------------------------------------------------------
// 安全检查和调试引脚
// ---------------------------------------------------------------------------
bool SerialConsole::writesAllowed() const {
  RobotStatus st = api_.status();
  return st.fault == ErrorCode::None && st.state == RobotState::Standby && !api_.sequenceActive() &&
         st.move != MoveStatus::Running && st.bucket != BucketStatus::Moving && st.target_v_mm_s == 0 &&
         st.v_mm_s == 0;
}

bool SerialConsole::isReservedPin(uint8_t pin) const {
  if (pin > kPinMax) return true;
  // 串口 D0/D1
  if (pin == 0 || pin == 1) return true;
  // 电机：EN/IN1/IN2
  if (pin == 5 || pin == 6 || pin == 8 || pin == 9 || pin == 10 || pin == 11) return true;
  // 板载 LED
  if (pin == 13) return true;
  // MPU6050 的 I2C
  if (pin == 20 || pin == 21) return true;
  // 舵机 D22～D25
  if (pin >= 22 && pin <= 25) return true;
  // A0、A1：两路超声波的 Trig
  if (pin == 54 || pin == 55) return true;
  // A8～A13：两路超声波的 Echo 和编码器
  if (pin >= 62 && pin <= 67) return true;
#if PIN_START_SIGNAL >= 0
  if (pin == static_cast<uint8_t>(PIN_START_SIGNAL)) return true;
#endif
  // 启动模式跳线
  if (pin == static_cast<uint8_t>(PIN_BOOT_MODE)) return true;
#if PIN_BATTERY_SENSE >= 0
  if (pin == static_cast<uint8_t>(PIN_BATTERY_SENSE)) return true;
#endif
  return false;
}

void SerialConsole::handleCalCommand(char** tok, uint8_t count) {
  // 不带子命令时等同于 cal status
  if (count < 2 || strcmp(tok[1], "status") == 0) {
    listing_ = Listing::CalStatus;
    list_index_ = 0;
    return;
  }
  lower(tok[1]);
  if (strcmp(tok[1], "get") == 0) {
    uint8_t index = 0;
    if (count >= 3 && cal::find(tok[2], index)) {
      char name[cal::kNameMaxLen];
      cal::name(index, name, sizeof(name));
      char out[64];
      uint8_t n = 0;
      appendText(out, n, name);
      appendText(out, n, "=");
      appendInt(out, n, cal::get(index));
      finishLine(port_, out, n);
    } else {
      emit("unknown calibration item");
    }
  } else if (strcmp(tok[1], "set") == 0) {
    uint8_t index = 0;
    int32_t value = 0;
    if (count >= 4 && cal::find(tok[2], index) && toInt(tok[3], value)) {
      send(CmdType::Calibrate, static_cast<int32_t>(CalOp::Set), index, value);
    } else {
      emit("usage: cal set <name> <value>");
    }
  } else if (strcmp(tok[1], "save") == 0) {
    send(CmdType::Calibrate, static_cast<int32_t>(CalOp::Save));
  } else if (strcmp(tok[1], "reset") == 0) {
    int32_t mask = static_cast<int32_t>(cal::Category::All);
    if (count >= 3 && !toInt(tok[2], mask)) {
      emit("usage: cal reset <mask>");
      return;
    }
    send(CmdType::Calibrate, static_cast<int32_t>(CalOp::Reset), mask);
  } else if (strcmp(tok[1], "abort") == 0) {
    send(CmdType::Calibrate, static_cast<int32_t>(CalOp::Abort));
  } else if (strcmp(tok[1], "range") == 0) {
    if (count >= 3) {
      lower(tok[2]);
      if (strcmp(tok[2], "start") == 0) {
        send(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangeStart));
        return;
      }
      if (strcmp(tok[2], "solve") == 0) {
        send(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangeSolve));
        return;
      }
      int32_t tape = 0;
      int32_t angle = 0;
      if (strcmp(tok[2], "point") == 0 && count >= 5 && toInt(tok[3], tape) && toInt(tok[4], angle)) {
        send(CmdType::Calibrate, static_cast<int32_t>(CalOp::RangePoint), tape, angle);
        return;
      }
    }
    emit("usage: cal range start|point <mm> <0.1deg>|solve");
  } else if (strcmp(tok[1], "imu") == 0) {
    if (count >= 3 && strcmp(tok[2], "level") == 0) {
      send(CmdType::Calibrate, static_cast<int32_t>(CalOp::ImuLevel));
    } else {
      emit("usage: cal imu level");
    }
  } else if (strcmp(tok[1], "arm") == 0) {
    if (count >= 3) {
      lower(tok[2]);
      if (strcmp(tok[2], "ground") == 0) {
        send(CmdType::Calibrate, static_cast<int32_t>(CalOp::ArmGround));
        return;
      }
      if (strcmp(tok[2], "show") == 0) {
        RobotStatus st = api_.status();
        char out[64];
        uint8_t n = 0;
        appendText(out, n, "arm tip x=");
        appendInt(out, n, st.arm_tip_x_mm);
        appendText(out, n, " z=");
        appendInt(out, n, st.arm_tip_z_mm);
        finishLine(port_, out, n);
        return;
      }
      int32_t joint = 0;
      int32_t value = 0;
      if (strcmp(tok[2], "jog") == 0 && count >= 5 && toInt(tok[3], joint) && toInt(tok[4], value)) {
        send(CmdType::SetServoPulse, joint, value);
        return;
      }
      if (strcmp(tok[2], "mark") == 0 && count >= 5 && toInt(tok[3], joint) && toInt(tok[4], value)) {
        send(CmdType::Calibrate, static_cast<int32_t>(CalOp::ArmMark), joint, value);
        return;
      }
      if (strcmp(tok[2], "solve") == 0 && count >= 4 && toInt(tok[3], joint)) {
        send(CmdType::Calibrate, static_cast<int32_t>(CalOp::ArmSolve), joint);
        return;
      }
    }
    emit("usage: cal arm jog <j> <us>|mark <j> <0.1deg>|solve <j>|ground|show");
  } else if (strcmp(tok[1], "pose") == 0) {
    int32_t pose = 0;
    int32_t joint = 0;
    if (count >= 4 && strcmp(tok[2], "save") == 0 && toInt(tok[3], pose)) {
      send(CmdType::Calibrate, static_cast<int32_t>(CalOp::PoseSave), pose);
    } else if (count >= 4 && toInt(tok[2], pose) && toInt(tok[3], joint)) {
      send(CmdType::Calibrate, static_cast<int32_t>(CalOp::PoseMark), pose, joint);
    } else {
      emit("usage: cal pose <pose> <joint> | cal pose save <pose>");
    }
  } else if (strcmp(tok[1], "scoop") == 0) {
    int32_t mm = 0;
    if (count >= 3 && toInt(tok[2], mm)) {
      send(CmdType::Calibrate, static_cast<int32_t>(CalOp::ScoopSet), mm);
    } else {
      emit("usage: cal scoop <mm>");
    }
  } else {
    emit("usage: cal status|get|set|save|reset|range|imu|arm|pose|scoop|abort");
  }
}

void SerialConsole::restoreDebugPin(uint32_t now_ms) {
  if (pin_debug_pin_ != 0xFF &&
      static_cast<int32_t>(now_ms - pin_debug_until_ms_) >= 0) {
    hal::pinConfig(pin_debug_pin_, hal::PinInput);
    pin_debug_pin_ = 0xFF;
  }
}

bool SerialConsole::paramMatchesPrefix(uint8_t index) const {
  if (params_prefix_len_ == 0) return true;
  char name[cfg::kNameMaxLen];
  cfg::name(index, name, sizeof(name));
  for (uint8_t i = 0; i < params_prefix_len_; ++i) {
    char c = name[i];
    if (c >= 'A' && c <= 'Z') c = static_cast<char>(c + ('a' - 'A'));
    if (c == 0 || c != params_prefix_[i]) return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// 事件和周期任务
// ---------------------------------------------------------------------------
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
  now_ms_ = now_ms;
  restoreDebugPin(now_ms);

  // 接收：交互模式逐字符编辑，否则按原来的方式攒一行
  int c;
  while ((c = port_.read()) >= 0) {
    if (interactive_) {
      handleInteractiveInput(c);
    } else if (c == '\n' || c == '\r') {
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
    while (list_index_ < cfg::kCount && !paramMatchesPrefix(list_index_)) ++list_index_;
    if (list_index_ < cfg::kCount) {
      emitParam(list_index_);
      ++list_index_;
    }
    if (list_index_ >= cfg::kCount) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::Tasks) {
    emitTask(list_index_);
    if (++list_index_ >= osa::taskCount()) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::State) {
    emitStateLine(list_index_);
    if (++list_index_ >= kStateLines) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::Help) {
    emitHelpLine(list_index_);
    if (++list_index_ >= kHelpLines) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::Range) {
    emitRangeLine(list_index_);
    if (++list_index_ >= kRangeLines) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::Info) {
    emitInfoLine(list_index_);
    if (++list_index_ >= kInfoLines) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::ParamInfo) {
    emitParamInfoLine(list_index_);
    if (++list_index_ >= 2) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
  } else if (listing_ == Listing::CalStatus) {
    emitCalLine(list_index_);
    if (++list_index_ >= kCalLines) {
      listing_ = Listing::None;
      prompt_pending_ = true;
    }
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

  // 交互模式：没有多行输出、非二进制遥测时，输出提示符
  if (interactive_ && listing_ == Listing::None && prompt_pending_ && log_mode_ != LogMode::Binary) {
    emitPromptLine(true);
  }
}