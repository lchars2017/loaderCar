/**
 * @file test/unit/test_boot_mode.cpp
 * @brief 启动模式跳线的测试：调试模式等待串口命令，运行模式上电自检完成后自动开始比赛流程。
 * @details
 * 模式由 main.cpp 在上电时读取 PIN_BOOT_MODE 的电平决定，这里直接用 RobotRig 的
 * runMode 参数注入模式。运行模式的自动启动只发生在「上电复位」，其它复位（看门狗、
 * 欠压、手动）回到待命，防止任务进行到一半复位后小车自己重新冲出去。
 */
#include "mock/mock_hal.h"
#include "support/robot_rig.h"
#include "test/framework/test.h"

namespace {

/**
 * @brief 运行到任务流程进入运行状态（GO_TO_B 及之后）。
 * @param[in,out] r 整车环境。
 * @param[in] timeout_ms 超时时间，单位 ms。
 * @return 进入运行状态时返回 true。
 */
bool reachesRunning(RobotRig& r, uint32_t timeout_ms) {
  return r.runUntilState(RobotState::GoToB, timeout_ms);
}

/**
 * @brief 读取当前状态并转换成整数，便于在检查中比较。
 * @param[in] r 整车环境。
 * @return 状态的整数值。
 */
int stateOf(RobotRig& r) { return static_cast<int>(r.state()); }

}  // namespace

// 调试模式（默认）：上电自检完成后停在待命，不自动开始任务。
TEST(boot_mode, debug_waits_for_command) {
  RobotRig r;  // runMode = false，默认
  CHECK(r.toStandby());
  r.run(500);  // 停留 500 ms 仍然在待命，没有自动启动
  CHECK_EQ(static_cast<int>(RobotState::Standby), stateOf(r));
}

// 运行模式 + 上电复位：自检完成后自动开始任务，不需要任何串口命令。
TEST(boot_mode, run_mode_auto_starts_on_power_on) {
  mock::setResetReason(hal::ResetPowerOn);
  RobotRig r(0, false, true);  // runMode = true
  CHECK(reachesRunning(r, 5000));
}

// 运行模式 + 看门狗复位：不自动开始，回到待命，防止复位后小车重新冲出去。
TEST(boot_mode, run_mode_does_not_restart_on_watchdog) {
  mock::setResetReason(hal::ResetWatchdog);
  RobotRig r(0, false, true);
  CHECK(r.toStandby());
  r.run(500);
  CHECK_EQ(static_cast<int>(RobotState::Standby), stateOf(r));
}

// 运行模式：串口不能启动任务、不能控制外设，但安全停车仍然可用。
TEST(boot_mode, run_mode_rejects_console_control) {
  mock::setResetReason(hal::ResetWatchdog);  // 不自动启动，便于检查待命下的串口命令
  RobotRig r(0, false, true);
  CHECK(r.toStandby());

  // 启动任务被拒绝
  CHECK(!r.command(CmdType::StartMission));
  CHECK_EQ(static_cast<int>(RejectReason::NotOwner), static_cast<int>(r.lastReject));

  // 行驶指令被拒绝
  CHECK(!r.command(CmdType::DriveStraight, 100, 100));
  CHECK_EQ(static_cast<int>(RejectReason::NotOwner), static_cast<int>(r.lastReject));

  // 安全停车仍然可用（不经过运行模式网关）
  CHECK(r.command(CmdType::StopMotion));
}