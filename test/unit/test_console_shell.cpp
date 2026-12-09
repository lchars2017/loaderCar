/**
 * @file test/unit/test_console_shell.cpp
 * @brief 串口 Shell 的测试：交互式编辑、历史、外设调试、参数和诊断命令。
 */
#include <string>

#include "config/calib.h"
#include "config/config.h"
#include "control/bucket/bucket_controller.h"
#include "mock/mock_hal.h"
#include "support/robot_rig.h"
#include "test/framework/test.h"

namespace {

/**
 * @brief 把原始字节送入串口并运行一段时间。
 * @param[in,out] r 整车环境。
 * @param[in] bytes 要送入的字节，不自动添加换行。
 * @param[in] ms 运行时间，单位 ms。
 * @return 串口新输出的内容。
 */
std::string runBytes(RobotRig& r, const std::string& bytes, uint32_t ms = 40) {
  size_t before = r.serial.tx.size();
  r.serial.rx += bytes;
  r.run(ms);
  return r.serial.tx.substr(before);
}

/**
 * @brief 把一行命令送入串口并运行一段时间。
 * @param[in,out] r 整车环境。
 * @param[in] line 命令内容，不含换行符。
 * @param[in] ms 运行时间，单位 ms。
 * @return 串口新输出的内容。
 */
std::string runCommand(RobotRig& r, const std::string& line, uint32_t ms = 40) {
  return runBytes(r, line + "\r\n", ms);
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

}  // namespace

TEST(console_shell, interactive_echo_and_prompt) {
  RobotRig r;
  CHECK(r.toStandby());
  r.setInteractive(true);
  r.serial.tx.clear();

  std::string out = runCommand(r, "get max_speed_mm_s");
  // 输入被回显，执行后回到提示符
  CHECK(out.find("get max_speed_mm_s\r\n") != std::string::npos);
  CHECK(out.find("max_speed_mm_s=") != std::string::npos);
  CHECK(out.rfind("loaderCar> ") != std::string::npos);
}

TEST(console_shell, interactive_backspace_and_crlf) {
  RobotRig r;
  CHECK(r.toStandby());
  r.setInteractive(true);
  r.serial.tx.clear();

  // 退格删掉 X，CRLF 只提交一次
  std::string out = runBytes(r, "stateX\b\r\n", 100);
  CHECK(out.find("unknown command") == std::string::npos);
  CHECK(out.find("state=STANDBY") != std::string::npos);
  // 只输出一份 state 列表
  size_t first = out.find("state=STANDBY");
  CHECK(first != std::string::npos);
  CHECK(out.find("state=STANDBY", first + 1) == std::string::npos);
}

TEST(console_shell, interactive_history_up_down) {
  RobotRig r;
  CHECK(r.toStandby());
  r.setInteractive(true);
  r.serial.tx.clear();

  std::string first = runCommand(r, "get max_speed_mm_s");
  CHECK(first.find("max_speed_mm_s=") != std::string::npos);

  // 上键召回上一条命令并再次执行
  std::string second = runBytes(r, "\x1b[A\r\n", 60);
  CHECK(second.find("get max_speed_mm_s") != std::string::npos);
  CHECK(second.find("max_speed_mm_s=") != std::string::npos);
  CHECK(second.rfind("loaderCar> ") != std::string::npos);
}

TEST(console_shell, interactive_ctrl_c_and_ctrl_u) {
  RobotRig r;
  CHECK(r.toStandby());
  r.setInteractive(true);
  r.serial.tx.clear();

  // Ctrl-C 取消当前行，不执行命令
  std::string cancelled = runBytes(r, "garbage\x03", 30);
  CHECK(cancelled.find("^C") != std::string::npos);
  CHECK(cancelled.find("unknown command") == std::string::npos);

  // Ctrl-U 清空已经输入的内容：最终执行的是 info
  std::string cleared = runBytes(r, "garbage\x15info\r\n", 60);
  CHECK(cleared.find("unknown command") == std::string::npos);
  CHECK(cleared.find("fw=") != std::string::npos);
}

TEST(console_shell, prompt_waits_for_listing) {
  RobotRig r;
  CHECK(r.toStandby());
  r.setInteractive(true);
  r.serial.tx.clear();

  std::string out = runBytes(r, "params\r\n", 10UL * (cfg::kCount + 5));
  char last_name[cfg::kNameMaxLen];
  cfg::name(static_cast<uint8_t>(cfg::kCount - 1), last_name, sizeof(last_name));
  size_t name_pos = out.rfind(last_name);
  size_t prompt_pos = out.rfind("loaderCar> ");
  CHECK(name_pos != std::string::npos);
  CHECK(prompt_pos != std::string::npos);
  CHECK(prompt_pos > name_pos);
}

TEST(console_shell, range_raw_sample) {
  RobotRig r;
  CHECK(r.toStandby());
  r.run(300);

  std::string out = runCommand(r, "range", 80);
  CHECK(out.find("raw L echo_us=") != std::string::npos);
  CHECK(out.find("raw R echo_us=") != std::string::npos);
  CHECK(out.find("samples L=") != std::string::npos);
  CHECK(out.find("samples R=") != std::string::npos);
  CHECK(r.status().range_sample_valid);
  CHECK(r.status().range_sample_right_valid);
}

TEST(console_shell, encoders_raw) {
  RobotRig r(0, true);
  CHECK(r.toStandby());
  // 编码器计数是直接跳变的，别让模拟陀螺仪把它当成巨大的角速度
  r.imuBroken = true;
  r.enc_left.ticks = 1234;
  r.enc_right.ticks = -567;

  std::string out = runCommand(r, "enc");
  CHECK(out.find("enc L=1234 R=-567") != std::string::npos);
}

TEST(console_shell, pulse_command_and_release) {
  RobotRig r;
  CHECK(r.toStandby());

  std::string out = runCommand(r, "pulse 0 1500 300");
  CHECK(firstLine(out) == "ok\r\n");
  CHECK_EQ(1500, r.servos[0].lastUs);
  CHECK_EQ(bucketUsToAngle(0, 1500), r.status().joints[0]);

  // 超时后解除覆盖：舵机保持最后的脉宽，不跳变
  r.run(400);
  CHECK_EQ(1500, r.servos[0].lastUs);

  // 后续正常动作从反算角度继续
  CHECK(firstLine(runCommand(r, "joint 0 900")) == "ok\r\n");
  r.run(6000);
  CHECK_EQ(900, r.status().joints[0]);

  // 非法关节被拒绝
  CHECK(runCommand(r, "pulse 4 1500").find("rejected: bad argument") != std::string::npos);
}

TEST(console_shell, motor_timeout_override) {
  RobotRig r;
  CHECK(r.toStandby());

  CHECK(firstLine(runCommand(r, "motor 300 -200 200")) == "ok\r\n");
  CHECK_EQ(300, r.left.power);
  CHECK_EQ(-200, r.right.power);

  // 显式给出的超时生效
  r.run(300);
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
}

TEST(console_shell, openloop_timeout) {
  RobotRig r;
  CHECK(r.toStandby());

  CHECK(firstLine(runCommand(r, "move openloop 200 0 300")) == "ok\r\n");
  r.run(100);
  CHECK_EQ(200, r.status().target_v_mm_s);

  // 超时后立即停车
  r.run(400);
  CHECK_EQ(0, r.status().target_v_mm_s);
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
}

TEST(console_shell, arc_and_hold) {
  RobotRig r;
  CHECK(r.toStandby());

  CHECK(firstLine(runCommand(r, "move arc 900 500 150")) == "ok\r\n");
  r.run(300);
  CHECK(firstLine(runCommand(r, "hold")) == "ok\r\n");
}

TEST(console_shell, gpio_read_write_restore) {
  RobotRig r;
  CHECK(r.toStandby());

  CHECK(firstLine(runCommand(r, "pin set 30 1 300")) == "ok\r\n");
  CHECK_EQ(static_cast<int>(hal::PinOutput), static_cast<int>(mock::gpioMode(30)));
  CHECK(mock::gpioLevel(30));

  std::string read = runCommand(r, "pin get 30");
  CHECK(read.find("pin 30 = 1") != std::string::npos);

  // 超时后恢复为输入
  r.run(400);
  CHECK_EQ(static_cast<int>(hal::PinInput), static_cast<int>(mock::gpioMode(30)));
}

TEST(console_shell, gpio_reserved_and_safety) {
  {
    RobotRig r;
    CHECK(r.toStandby());
    CHECK(runCommand(r, "pin set 5 1").find("reserved pin") != std::string::npos);
    CHECK(runCommand(r, "pin set 13 1").find("reserved pin") != std::string::npos);
    CHECK(runCommand(r, "pin set 22 1").find("reserved pin") != std::string::npos);
    CHECK(runCommand(r, "pin set 54 1").find("reserved pin") != std::string::npos);
  }
  {
    RobotRig r;
    CHECK(r.toStandby());
    r.api().raiseFault(ErrorCode::SensorLost);
    CHECK(runCommand(r, "pin set 30 1").find("rejected: fault active") != std::string::npos);
  }
  {
    RobotRig r;
    CHECK(r.toStandby());
    CHECK(r.command(CmdType::StartMission));
    CHECK(r.runUntilState(RobotState::GoToB, 500));
    CHECK(runCommand(r, "motor 100 100").find("rejected: not owner") != std::string::npos);
    CHECK(runCommand(r, "pulse 0 1500").find("rejected: not owner") != std::string::npos);
    CHECK(runCommand(r, "pin set 30 1").find("rejected: bad state") != std::string::npos);
  }
}

TEST(console_shell, param_info_prefix_defaults) {
  RobotRig r;
  CHECK(r.toStandby());

  CHECK(firstLine(runCommand(r, "set max_speed_mm_s 250")) == "ok\r\n");
  std::string info = runCommand(r, "param max_speed_mm_s");
  CHECK(info.find("max_speed_mm_s=250") != std::string::npos);
  CHECK(info.find("min=20 max=1000 def=300") != std::string::npos);

  // 前缀过滤只列出 motor_* 参数
  std::string filtered = runCommand(r, "params motor", 100);
  CHECK(filtered.find("motor_l_deadband") != std::string::npos);
  CHECK(filtered.find("wheel_base_mm") == std::string::npos);

  // defaults 只改 RAM，不覆盖已经保存的 EEPROM
  CHECK(firstLine(runCommand(r, "save")) == "ok\r\n");
  CHECK(firstLine(runCommand(r, "defaults")) == "ok\r\n");
  CHECK_EQ(300, cfg::get(cfg::Id::max_speed_mm_s));
  CHECK(cfg::load());
  CHECK_EQ(250, cfg::get(cfg::Id::max_speed_mm_s));
}

TEST(console_shell, info_reports_diagnostics) {
  RobotRig r;
  CHECK(r.toStandby());

  std::string out = runCommand(r, "info", 60);
  CHECK(out.find("fw=") != std::string::npos);
  CHECK(out.find("uptime_ms=") != std::string::npos);
  CHECK(out.find("free_ram=4096") != std::string::npos);
  CHECK(out.find("reset=power_on") != std::string::npos);
  CHECK(out.find("watchdog=on") != std::string::npos);
  CHECK(out.find("cal_mask=") != std::string::npos);
}

TEST(console_shell, cal_status_get_and_set) {
  RobotRig r;
  CHECK(r.toStandby());
  cal::defaults();

  std::string status = runCommand(r, "cal status", 120);
  CHECK(status.find("cal mask=") != std::string::npos);
  CHECK(status.find("sess=") != std::string::npos);
  CHECK(status.find("range fwd_l=") != std::string::npos);

  std::string get = runCommand(r, "cal get range_l_fwd_mm");
  CHECK(get.find("range_l_fwd_mm=130") != std::string::npos);
  std::string set = runCommand(r, "cal set range_l_fwd_mm 140");
  CHECK(set.find("ok") != std::string::npos);
  CHECK_EQ(140, cal::get(cal::Id::range_l_fwd_mm));
  CHECK(cal::valid(cal::Category::RangeForward));

  // 标定值可以通过 cal save 持久化，重新上电后从标定槽恢复
  CHECK(r.command(CmdType::Calibrate, static_cast<int32_t>(CalOp::Save)));
  cal::defaults();
  CHECK(cal::load());
  CHECK_EQ(140, cal::get(cal::Id::range_l_fwd_mm));
  cal::defaults();
}