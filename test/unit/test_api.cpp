/**
 * @file test/unit/test_api.cpp
 * @brief 调度接口的单元测试：互锁、指令源仲裁、故障处理、安全监控。
 */
#include "config/config.h"
#include "support/robot_rig.h"
#include <string>

#include "test/framework/test.h"

using Reason = RejectReason;

namespace {

/**
 * @brief 等待工作臂完成当前的动作。
 * @param[in,out] r 整车环境。
 * @param[in] ms 最长等待时间，单位 ms。
 */
void waitBucket(RobotRig& r, uint32_t ms = 10000) {
  for (uint32_t i = 0; i < ms && r.status().bucket == BucketStatus::Moving; ++i) r.step();
}

}  // namespace

TEST(api, boots_into_standby) {
  RobotRig r;
  CHECK_EQ(static_cast<int>(RobotState::Init), static_cast<int>(r.state()));
  CHECK(r.toStandby());
  CHECK_EQ(static_cast<int>(ControlMode::None), static_cast<int>(r.status().mode));
  CHECK(!r.hasFault());
  // 上电后电机没有输出，工作臂在行驶姿态
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
  CHECK(r.status().bucket != BucketStatus::Moving);
  CHECK_EQ(0, r.status().joints[0]);
  // 自检时收到了有效的距离样本
  CHECK_EQ(static_cast<int>(RangeQuality::Good), static_cast<int>(r.status().range_raw.quality));
}

TEST(api, selfcheck_fails_without_valid_sample) {
  RobotRig r;
  r.sensorBroken = true;
  r.run(1500);  // 自检的超时是 1 s
  CHECK_EQ(static_cast<int>(RobotState::Fault), static_cast<int>(r.state()));
  CHECK_EQ(static_cast<int>(ErrorCode::SelfCheck), static_cast<int>(r.fault()));
}

TEST(api, start_and_stop_mission) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::StartMission));
  CHECK_EQ(static_cast<int>(ControlMode::Auto), static_cast<int>(r.status().mode));
  CHECK(r.runUntilState(RobotState::GoToB, 200));
  r.run(300);  // 进入状态并发出第一段轨迹的指令之后，小车开始加速
  CHECK(r.status().v_mm_s > 0);

  // 停止指令立即执行，任务中止，回到待命
  CHECK(r.command(CmdType::StopMotion));
  CHECK_EQ(static_cast<int>(RobotState::Standby), static_cast<int>(r.state()));
  CHECK_EQ(static_cast<int>(ControlMode::None), static_cast<int>(r.status().mode));
  r.run(500);
  CHECK_EQ(0, r.status().target_v_mm_s);
  CHECK(!r.hasFault());
}

TEST(api, start_signal_launches_mission) {
  RobotRig r;
  CHECK(r.toStandby());
  r.api().setStartSignal(true);
  CHECK(r.runUntilState(RobotState::GoToB, 200));
  CHECK_EQ(static_cast<int>(ControlMode::Auto), static_cast<int>(r.status().mode));
}

TEST(api, start_is_refused_unless_standby) {
  RobotRig r;
  CHECK(r.toStandby());
  r.command(CmdType::StartMission);
  CHECK(r.runUntilState(RobotState::GoToB, 200));
  CHECK(!r.command(CmdType::StartMission));  // 任务已经在执行
  CHECK_EQ(static_cast<int>(Reason::NotOwner), static_cast<int>(r.lastReject));
}

// 互锁：只有在工作臂处于行驶姿态时才允许高速行驶
TEST(api, interlock_high_speed_requires_arm_in_travel_pose) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::ScoopDown)));
  waitBucket(r);
  CHECK(!r.command(CmdType::DriveStraight, 1000, 300));
  CHECK_EQ(static_cast<int>(Reason::InterlockArm), static_cast<int>(r.lastReject));
  CHECK_EQ(0, r.left.power);

  // 铲取时的低速（不超过 scoop_speed_mm_s）是允许的
  CHECK(r.command(CmdType::DriveStraight, 150, 80));
  r.run(4000);
}

// 互锁：小车正在行驶时不能转动工作臂
TEST(api, interlock_arm_cannot_move_while_driving) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::DriveOpenLoop, 200, 0));
  r.run(300);
  CHECK(!r.command(CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::Lift)));
  CHECK_EQ(static_cast<int>(Reason::InterlockSpeed), static_cast<int>(r.lastReject));

  // 停车之后可以
  r.command(CmdType::Halt);
  CHECK(r.command(CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::Lift)));
}

// 互锁和仲裁对任务流程同样有效：任务流程自己发出的指令也要经过检查
TEST(api, mission_commands_are_rejected_without_control) {
  RobotRig r;
  CHECK(r.toStandby());
  // 没有控制权的指令源发出的运动指令被拒绝
  Command cmd = {CmdType::DriveStraight, CmdSource::Mission, {1000, 300, 0, 0}};
  CommandResult result = {false, Reason::None};
  CHECK(!r.api().command(cmd, result));
  CHECK_EQ(static_cast<int>(Reason::NotOwner), static_cast<int>(result.reason));

  cmd.source = CmdSource::External;  // 外部控制默认关闭
  CHECK(!r.api().command(cmd, result));
  CHECK_EQ(static_cast<int>(Reason::ExternalDisabled), static_cast<int>(result.reason));
}

TEST(api, other_source_cannot_interrupt_mission) {
  RobotRig r;
  CHECK(r.toStandby());
  r.command(CmdType::StartMission);
  CHECK(r.runUntilState(RobotState::GoToB, 200));

  // 任务流程拥有控制权：手动指令被拒绝
  CHECK(!r.command(CmdType::DriveStraight, 500, 200));
  CHECK_EQ(static_cast<int>(Reason::NotOwner), static_cast<int>(r.lastReject));
  CHECK(!r.command(CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::Lift)));
  // 外部控制器即使打开了开关，也不能打断正在执行的任务
  cfg::set(cfg::Id::external_control_enabled, 1);
  Command ext = {CmdType::DriveStraight, CmdSource::External, {500, 200, 0, 0}};
  CommandResult result = {false, Reason::None};
  CHECK(!r.api().command(ext, result));
  CHECK_EQ(static_cast<int>(Reason::NotOwner), static_cast<int>(result.reason));

  // 但是停止指令不受仲裁限制，任何指令源发出都立即执行
  Command stop = {CmdType::StopMotion, CmdSource::External, {0, 0, 0, 0}};
  CHECK(r.api().command(stop, result));
  CHECK_EQ(static_cast<int>(RobotState::Standby), static_cast<int>(r.state()));
}

TEST(api, external_control_when_enabled) {
  RobotRig r;
  CHECK(r.toStandby());
  cfg::set(cfg::Id::external_control_enabled, 1);
  Command cmd = {CmdType::DriveStraight, CmdSource::External, {300, 200, 0, 0}};
  CommandResult result = {false, Reason::None};
  CHECK(r.api().command(cmd, result));
  CHECK_EQ(static_cast<int>(ControlMode::External), static_cast<int>(r.status().mode));
  // 外部控制器拥有控制权时，手动指令被拒绝
  CHECK(!r.command(CmdType::DriveStraight, 300, 200));
  CHECK_EQ(static_cast<int>(Reason::NotOwner), static_cast<int>(r.lastReject));
}

TEST(api, fault_blocks_motion_until_reset) {
  RobotRig r;
  CHECK(r.toStandby());
  r.api().raiseFault(ErrorCode::SensorLost);

  CHECK_EQ(static_cast<int>(RobotState::Fault), static_cast<int>(r.state()));
  CHECK_EQ(static_cast<int>(RobotState::Standby), static_cast<int>(r.status().fault_state));
  // 故障停机：电机停止
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
  // 有故障没有复位时不接受任何运动指令
  CHECK(!r.command(CmdType::DriveStraight, 500, 200));
  CHECK_EQ(static_cast<int>(Reason::FaultActive), static_cast<int>(r.lastReject));
  CHECK(!r.command(CmdType::StartMission));
  // 故障状态一直保持
  r.run(2000);
  CHECK_EQ(static_cast<int>(RobotState::Fault), static_cast<int>(r.state()));

  // 复位之后重新自检，回到待命
  CHECK(r.command(CmdType::ResetFault));
  CHECK_EQ(static_cast<int>(ErrorCode::None), static_cast<int>(r.fault()));
  CHECK(r.runUntilState(RobotState::Standby, 2000));
  CHECK(!r.hasFault());
  // 再次复位：没有故障时被拒绝
  CHECK(!r.command(CmdType::ResetFault));
  CHECK_EQ(static_cast<int>(Reason::BadState), static_cast<int>(r.lastReject));
}

TEST(api, fault_keeps_servos_holding) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::ScoopDown)));
  r.run(400);
  r.api().raiseFault(ErrorCode::StateTimeout);
  // 舵机保持当前角度：不再有新的脉宽，工作臂没有回到初始位
  uint32_t writes = r.servos[0].writes;
  uint16_t held = r.servos[0].lastUs;
  r.run(1000);
  CHECK_EQ(writes, r.servos[0].writes);
  CHECK(held != 500);  // 不是初始位
  CHECK(r.status().bucket == BucketStatus::Idle);
}

TEST(api, second_fault_does_not_replace_the_first) {
  RobotRig r;
  CHECK(r.toStandby());
  r.api().raiseFault(ErrorCode::SensorLost);
  r.api().raiseFault(ErrorCode::Obstacle);
  CHECK_EQ(static_cast<int>(ErrorCode::SensorLost), static_cast<int>(r.fault()));
}

TEST(api, obstacle_stops_vehicle) {
  RobotRig r;
  CHECK(r.toStandby());
  // 前方 50 mm 处有障碍物，小于紧急停车距离（默认 80 mm）
  r.fixedDistance = 50;
  CHECK(r.command(CmdType::DriveOpenLoop, 100, 0));
  r.run(300);
  CHECK_EQ(static_cast<int>(ErrorCode::Obstacle), static_cast<int>(r.fault()));
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
}

TEST(api, nearby_obstacle_slows_vehicle_down) {
  RobotRig r;
  CHECK(r.toStandby());
  // 前方 300 mm：小于减速距离（默认 400 mm），大于紧急停车距离（默认 80 mm）
  r.fixedDistance = 300;
  CHECK(r.command(CmdType::DriveOpenLoop, 200, 0));
  r.run(1500);
  CHECK(!r.hasFault());
  CHECK_EQ(100, r.status().v_mm_s);  // 目标车速减半

  // 障碍物变远之后恢复车速
  r.fixedDistance = 2000;
  r.run(1500);
  CHECK_EQ(200, r.status().v_mm_s);
}

TEST(api, obstacle_is_ignored_when_not_driving_forward) {
  RobotRig r;
  CHECK(r.toStandby());
  r.fixedDistance = 100;  // 离墙面很近，但小车是静止的
  r.run(500);
  CHECK(!r.hasFault());
}

TEST(api, sensor_lost_during_mission) {
  RobotRig r;
  CHECK(r.toStandby());
  r.command(CmdType::StartMission);
  CHECK(r.runUntilState(RobotState::GoToB, 200));
  r.sensorBroken = true;
  r.run(1600);  // 每路每 120 ms 测量一次，连续 10 次没有回波需要 1.2 s
  CHECK_EQ(static_cast<int>(ErrorCode::SensorLost), static_cast<int>(r.fault()));
  CHECK_EQ(static_cast<int>(RobotState::Fault), static_cast<int>(r.state()));
}

TEST(api, sensor_lost_in_standby_is_not_a_fault) {
  RobotRig r;
  CHECK(r.toStandby());
  r.sensorBroken = true;
  r.run(1600);
  CHECK(!r.hasFault());
  CHECK(!r.status().sensor_healthy);
}

TEST(api, event_queue_overflow_raises_fault) {
  RobotRig r;
  CHECK(r.toStandby());
  for (uint8_t i = 0; i < osa::kEventQueueSize; ++i) osa::eventPost(1, i);
  osa::eventPost(1, 99);  // 溢出
  r.run(20);
  CHECK_EQ(static_cast<int>(ErrorCode::EventOverflow), static_cast<int>(r.fault()));
}

TEST(api, bucket_timeout_raises_fault) {
  RobotRig r;
  CHECK(r.toStandby());
  cfg::set(cfg::Id::bucket_move_timeout_ms, 100);  // 配置表允许的最小时限
  CHECK(r.command(CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::Dump)));
  r.run(400);
  CHECK_EQ(static_cast<int>(ErrorCode::BucketTimeout), static_cast<int>(r.fault()));
}

TEST(api, manual_motor_output_and_timeout) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::SetMotorOutput, 300, -200));
  CHECK_EQ(300, r.left.power);
  CHECK_EQ(-200, r.right.power);
  CHECK_EQ(static_cast<int>(ControlMode::Manual), static_cast<int>(r.status().mode));

  r.run(400);
  CHECK_EQ(300, r.left.power);  // 400 ms 之后仍然有效

  // 调试指令中断超过 500 ms 就自动停车
  r.run(150);
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);

  // 之后的行驶指令恢复速度控制
  CHECK(r.command(CmdType::DriveOpenLoop, 100, 0));
  r.run(500);
  CHECK(r.left.power > 0);
}

TEST(api, manual_motor_output_is_refused_while_mission_runs) {
  RobotRig r;
  CHECK(r.toStandby());
  r.command(CmdType::StartMission);
  CHECK(r.runUntilState(RobotState::GoToB, 200));
  CHECK(!r.command(CmdType::SetMotorOutput, 300, 300));
  CHECK_EQ(static_cast<int>(Reason::NotOwner), static_cast<int>(r.lastReject));
}

TEST(api, run_sequence_from_console) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Scoop)));
  CHECK(r.api().sequenceActive());
  CHECK_EQ(static_cast<int>(ControlMode::Manual), static_cast<int>(r.status().mode));
  // 序列执行期间不能再启动一个序列
  CHECK(!r.command(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Dump)));
  // 也不能启动任务
  CHECK(!r.command(CmdType::StartMission));

  // 铲取序列的最后一步是转到搬运姿态
  for (uint32_t i = 0; i < 20000 && r.api().sequenceActive(); ++i) r.step();
  CHECK(!r.api().sequenceActive());
  CHECK(!r.hasFault());
  BucketPose want;
  BucketController::poseAngles(PoseId::Carry, want);
  for (uint8_t j = 0; j < 4; ++j) CHECK_EQ(want[j], r.status().joints[j]);
  // 任务状态没有改变
  CHECK_EQ(static_cast<int>(RobotState::Standby), static_cast<int>(r.state()));
}

TEST(api, sequence_is_refused_when_arm_is_not_ready) {
  RobotRig r;
  CHECK(!r.command(CmdType::RunSequence, static_cast<int32_t>(SequenceId::Scoop)));
  CHECK_EQ(static_cast<int>(Reason::BadState), static_cast<int>(r.lastReject));  // 还没有进入待命
}

TEST(api, set_and_save_parameters) {
  RobotRig r;
  CHECK(r.toStandby());
  CHECK(r.command(CmdType::SetParam, static_cast<int32_t>(cfg::Id::max_speed_mm_s), 250));
  CHECK_EQ(250, cfg::get(cfg::Id::max_speed_mm_s));
  // 新的车速上限立即生效
  r.run(30);
  r.command(CmdType::DriveOpenLoop, 500, 0);
  r.run(2000);
  CHECK_EQ(250, r.status().v_mm_s);

  CHECK(r.command(CmdType::Halt));  // 行驶中不能修改配置，先停车
  CHECK(!r.command(CmdType::SetParam, static_cast<int32_t>(cfg::Id::max_speed_mm_s), 5000));  // 超出范围
  CHECK_EQ(static_cast<int>(Reason::BadArgument), static_cast<int>(r.lastReject));
  CHECK_EQ(250, cfg::get(cfg::Id::max_speed_mm_s));

  CHECK(r.command(CmdType::SaveParams));
  cfg::defaults();
  CHECK(cfg::load());  // 保存的数据可以读回来
  CHECK_EQ(250, cfg::get(cfg::Id::max_speed_mm_s));
}

TEST(api, parameters_cannot_change_while_driving) {
  RobotRig r;
  CHECK(r.toStandby());
  r.command(CmdType::DriveOpenLoop, 100, 0);
  r.run(100);
  CHECK(!r.command(CmdType::SetParam, static_cast<int32_t>(cfg::Id::max_speed_mm_s), 250));
  CHECK_EQ(static_cast<int>(Reason::BadState), static_cast<int>(r.lastReject));
}

TEST(api, events_are_reported) {
  RobotRig r;
  CHECK(r.toStandby());
  // 事件由串口任务取走并以文字形式输出
  size_t before = r.serial.tx.size();
  CHECK(r.command(CmdType::DriveStraight, 300, 200));
  for (uint32_t i = 0; i < 6000 && r.status().move != MoveStatus::Done; ++i) r.step();
  CHECK_EQ(MoveStatus::Done, r.status().move);
  CHECK(r.serial.tx.substr(before).find("event MOVE_DONE") != std::string::npos);
}
