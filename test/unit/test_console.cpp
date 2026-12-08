/**
 * @file test/unit/test_console.cpp
 * @brief 串口调试指令源的单元测试：命令解析、拒绝原因、参数、事件、遥测和任务统计。
 */
#include <string>

#include "config/config.h"
#include "support/robot_rig.h"
#include "test/framework/test.h"

namespace {

/**
 * @brief 把一行命令送入串口并运行一段时间。
 * @param[in,out] r 整车环境。
 * @param[in] line 命令内容，不含换行符。
 * @param[in] ms 运行时间，单位 ms。
 * @return 串口新输出的内容（可能包含命令之后产生的事件行）。
 */
std::string runCommand(RobotRig& r, const std::string& line, uint32_t ms = 30) {
  size_t before = r.serial.tx.size();
  r.serial.rx = line + "\r\n";
  r.run(ms);
  return r.serial.tx.substr(before);
}

/**
 * @brief 取输出的第一行（含行结束符）。
 * @param[in] out 串口输出。
 * @return 第一行的内容；没有换行时返回全部内容。
 */
std::string firstLine(const std::string& out) {
  size_t end = out.find('\n');
  return end == std::string::npos ? out : out.substr(0, end + 1);
}

/**
 * @brief 统计二进制遥测帧的数量，并检查每一帧的格式和 CRC。
 * @param[in] data 串口输出中的一段数据，从一帧的起点开始。
 * @return 遥测帧的数量。
 */
size_t countTelemetryFrames(const std::string& data) {
  size_t frames = 0;
  size_t i = 0;
  while (i + 2 <= data.size()) {
    const uint8_t* f = reinterpret_cast<const uint8_t*>(data.data() + i);
    if (f[0] != 0xA5) break;
    if (f[1] == 0x5A) {
      // 遥测帧：[0xA5][0x5A][31][数据][CRC]
      if (i + SerialConsole::kBinaryFrame > data.size()) break;
      CHECK_EQ(SerialConsole::kBinaryPayload, f[2]);
      CHECK_EQ(SerialConsole::crc8(f + 2, SerialConsole::kBinaryPayload + 1), f[SerialConsole::kBinaryFrame - 1]);
      ++frames;
      i += SerialConsole::kBinaryFrame;
    } else if (f[1] == 0x5B) {
      // 事件帧：[0xA5][0x5B][3][事件][参数][CRC]
      if (i + SerialConsole::kBinaryEventFrame > data.size()) break;
      CHECK_EQ(3, f[2]);
      CHECK_EQ(SerialConsole::crc8(f + 2, 4), f[SerialConsole::kBinaryEventFrame - 1]);
      i += SerialConsole::kBinaryEventFrame;
    } else {
      CHECK(false);  // 未知的帧类型
      break;
    }
  }
  return frames;
}

}  // namespace

TEST(console, start_stop_and_state) {
  RobotRig r;
  CHECK(r.toStandby());
  std::string reply = runCommand(r, "start", 100);  // 状态切换发生在之后的 1～2 个周期内
  CHECK(firstLine(reply) == "ok\r\n");
  CHECK(r.runUntilState(RobotState::GoToB, 500));
  CHECK(firstLine(runCommand(r, "stop")) == "ok\r\n");
  CHECK_EQ(RobotState::Standby, r.state());

  // 没有参数的指令不区分大小写
  std::string state = runCommand(r, "STATE", 80);  // 5 行状态，每个周期输出一行
  CHECK(state.find("state=STANDBY") != std::string::npos);
  CHECK(state.find("fault=0") != std::string::npos);
  CHECK(state.find("batches=0/2") != std::string::npos);
}

TEST(console, events_are_reported_as_text) {
  RobotRig r;
  CHECK(r.toStandby());
  // 清空上电期间的事件
  r.run(50);
  size_t before = r.serial.tx.size();
  std::string reply = runCommand(r, "start", 100);  // 状态切换发生在之后的 1～2 个周期内
  CHECK(firstLine(reply) == "ok\r\n");
  CHECK(r.serial.tx.substr(before).find("event STATE GO_TO_B") != std::string::npos);
  // 事件队列被及时取走，不会溢出
  CHECK(!r.hasFault());
}

TEST(console, rejected_command_reports_reason) {
  RobotRig r;
  CHECK(r.toStandby());
  // 工作臂放下铲斗（既不是行驶姿态，也不是搬运姿态）时，高速行驶被互锁拒绝
  CHECK(firstLine(runCommand(r, "pose 2")) == "ok\r\n");
  r.run(6000);
  std::string out = runCommand(r, "move straight 1000 300");
  CHECK(firstLine(out) == "rejected: interlock: arm is not in travel pose\r\n");
  // 低速行驶是允许的
  CHECK(firstLine(runCommand(r, "move straight 100 80")) == "ok\r\n");
}

TEST(console, manual_motor_command) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(firstLine(runCommand(r, "motor 300 -200")) == "ok\r\n");
  CHECK_EQ(300, r.left.power);
  CHECK_EQ(-200, r.right.power);
  // 格式不对时给出用法
  CHECK(runCommand(r, "motor abc").find("usage") != std::string::npos);
}

TEST(console, joint_and_pose_commands) {
  RobotRig r;
  CHECK(r.toStandby());
  // 调节单个关节：其他关节保持当前角度
  CHECK(firstLine(runCommand(r, "joint 1 900")) == "ok\r\n");
  r.run(6000);
  CHECK_EQ(900, r.status().joints[1]);
  CHECK_EQ(0, r.status().joints[0]);
  CHECK(!r.hasFault());
  CHECK(firstLine(runCommand(r, "pose 3")) == "ok\r\n");
  r.run(8000);
  CHECK_EQ(1500, r.status().joints[0]);  // 预设姿态「举升」
}

TEST(console, move_command_runs_a_segment) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(firstLine(runCommand(r, "move straight 300 200")) == "ok\r\n");
  r.run(4000);
  CHECK_NEAR(300.0, r.status().pose.x_mm, 5.0);
  CHECK(firstLine(runCommand(r, "move turn -900 120")) == "ok\r\n");
  r.run(4000);
  CHECK_NEAR(-90.0, r.status().pose.theta_rad * 180.0f / 3.14159265f, 1.0);
}

TEST(console, parameters) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(firstLine(runCommand(r, "set max_speed_mm_s 250")) == "ok\r\n");
  CHECK_EQ(250, cfg::get(cfg::Id::max_speed_mm_s));
  CHECK(firstLine(runCommand(r, "get max_speed_mm_s")) == "max_speed_mm_s=250\r\n");
  CHECK(runCommand(r, "set no_such_name 1").find("usage") != std::string::npos);
  CHECK(runCommand(r, "get no_such_name").find("unknown") != std::string::npos);
  CHECK(firstLine(runCommand(r, "save")) == "ok\r\n");
  CHECK(cfg::load());  // 保存的数据可以读回来
  CHECK_EQ(250, cfg::get(cfg::Id::max_speed_mm_s));
}

TEST(console, lists_all_parameters) {
  RobotRig r;
  CHECK(r.toStandby());
  size_t before = r.serial.tx.size();
  r.serial.rx = "params\r\n";
  // 每个周期输出一行，所以列表需要 cfg::kCount 个以上的周期
  r.run(10UL * (cfg::kCount + 2));
  std::string out = r.serial.tx.substr(before);
  size_t lines = 0;
  for (char c : out) {
    if (c == '\n') ++lines;
  }
  CHECK(lines >= cfg::kCount);
  // 第一行是第 0 号参数
  char name[cfg::kNameMaxLen];
  cfg::name(0, name, sizeof(name));
  CHECK(out.find(name) != std::string::npos);
}

TEST(console, log_text_and_binary) {
  RobotRig r;
  CHECK(r.toStandby());
  // 关闭状态：不发送遥测
  size_t before = r.serial.tx.size();
  r.run(1000);
  CHECK_EQ(before, r.serial.tx.size());

  CHECK(firstLine(runCommand(r, "log on")) == "log: text\r\n");
  r.run(1000);  // 每 200 ms 一行
  CHECK(r.serial.tx.size() > before + 100);
  CHECK(r.serial.tx.find("state=STANDBY") != std::string::npos);

  CHECK(firstLine(runCommand(r, "log bin")) == "log: binary\r\n");
  // 二进制遥测帧每 20 ms 一帧：1000 ms 内有 45～50 帧，每一帧的格式和 CRC 都正确
  size_t start = r.serial.tx.size();
  r.run(1000);
  size_t frames = countTelemetryFrames(r.serial.tx.substr(start));
  CHECK(frames >= 45 && frames <= 50);
  // 周期任务没有因为发送遥测而阻塞：状态仍然是待命
  CHECK_EQ(RobotState::Standby, r.state());

  CHECK(firstLine(runCommand(r, "log off")) == "log: off\r\n");
  r.run(200);  // 等待之前产生的事件输出完
  before = r.serial.tx.size();
  r.run(500);
  CHECK_EQ(before, r.serial.tx.size());  // 关闭之后不再发送遥测，待命时也没有事件
}

TEST(console, tasks_reports_scheduler_statistics) {
  RobotRig r;
  CHECK(r.toStandby());
  size_t before = r.serial.tx.size();
  r.serial.rx = "tasks\r\n";
  r.run(200);  // 每个周期输出一个任务的统计，共 6 个任务
  std::string out = r.serial.tx.substr(before);
  // 6 个周期任务
  size_t tasks = 0;
  size_t pos = 0;
  while ((pos = out.find("task ", pos)) != std::string::npos) {
    ++tasks;
    pos += 5;
  }
  CHECK_EQ(6, static_cast<int>(tasks));
  CHECK(out.find("period_ms=10") != std::string::npos);
  CHECK(out.find("period_ms=60") != std::string::npos);
}

TEST(console, unknown_command_and_help) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(runCommand(r, "frobnicate").find("unknown command") != std::string::npos);
  CHECK(runCommand(r, "help", 80).find("motor") != std::string::npos);
}

TEST(console, output_is_dropped_when_buffer_is_full) {
  RobotRig r;
  CHECK(r.toStandby());
  // 发送缓冲区只剩 5 个字节：一整行放不下，直接丢弃，不等待
  r.drainSerial = false;
  r.serial.freeBytes = 5;
  size_t before = r.serial.tx.size();
  runCommand(r, "state", 20);
  // "state" 的回复每行都超过 5 个字节，一行也放不下
  CHECK_EQ(before, r.serial.tx.size());
  CHECK_EQ(RobotState::Standby, r.state());  // 周期任务没有被阻塞
}
