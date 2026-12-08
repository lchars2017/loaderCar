/**
 * @file test/unit/test_mission.cpp
 * @brief 任务状态机的单元测试。
 * @details
 * 第一部分直接驱动状态机：用一个记录指令的假调度接口，手工构造状态，
 * 按状态表逐条验证状态迁移，包括每个运行状态的超时和故障出口。
 * 第二部分测试轨迹段执行器和动作序列执行器。
 * 第三部分用整车的模拟环境跑完整任务（单批、多批、故障、中止）。
 */
#include <stdio.h>
#include <string>
#include <vector>

#include "app/mission/mission_sm.h"
#include "config/mission_table.h"
#include "support/robot_rig.h"
#include "test/framework/test.h"

namespace {

/**
 * @brief 把枚举转换成整数，方便在检查中比较。
 * @param[in] value 枚举值。
 * @return 枚举的整数值。
 */
template <class T>
int asInt(T value) {
  return static_cast<int>(value);
}

/** @brief 记录指令的假调度接口。可以在每次 update() 之间手工修改 status。 */
struct FakeSink : CommandSink {
  std::vector<Command> commands;  ///< 收到的全部指令
  CmdType lastType = CmdType::StopMotion;  ///< 最近一条指令的类型
  int32_t lastArg0 = 0;  ///< 最近一条指令的第一个参数
  int32_t lastArg1 = 0;  ///< 最近一条指令的第二个参数
  int32_t lastArg2 = 0;  ///< 最近一条指令的第三个参数
  ErrorCode raised = ErrorCode::None;  ///< 最近一次报告的故障
  int raiseCount = 0;  ///< 报告故障的次数
  bool rejectAll = false;  ///< true 时拒绝所有指令
  MissionStateMachine* sm = 0;  ///< 所属的状态机，报故障时让它转到 FAULT

  /**
   * @brief 记录一条指令。
   * @param[in] cmd 指令。
   * @param[out] result 指令的结果。
   * @return 指令被接受时返回 true。
   */
  bool command(const Command& cmd, CommandResult& result) override {
    commands.push_back(cmd);
    lastType = cmd.type;
    lastArg0 = cmd.arg[0];
    lastArg1 = cmd.arg[1];
    lastArg2 = cmd.arg[2];
    result.accepted = !rejectAll;
    return !rejectAll;
  }

  /**
   * @brief 报告故障。与真实的调度接口一样，让状态机转到 FAULT。
   * @param[in] err 故障码。
   */
  void raiseFault(ErrorCode err) override {
    raised = err;
    ++raiseCount;
    if (sm != 0) sm->forceFault();
  }
};

/** @brief 直接驱动状态机的测试环境。 */
struct SmRig {
  StereoAlignController align;  ///< 距离对位控制器
  MissionStateMachine sm;       ///< 被测状态机
  FakeSink sink;                ///< 假调度接口
  RobotStatus st;               ///< 手工构造的整车状态
  uint32_t now_ms = 1000;       ///< 虚拟时钟

  SmRig() : sm(align) {
    cfg::defaults();
    memset(&st, 0, sizeof(st));
    st.range_raw = RangeReading{1000, RangeQuality::Good, 10};
    st.range = RangeReading{1000, RangeQuality::Good, 10};
    st.range_mean_mm = 1000;  // 两路的平均距离
    st.range_mean_valid = true;
    st.imu_healthy = true;  // 姿态传感器工作正常
    st.angle_valid = true;  // 相对角有效，并且在死区内
    st.angle_deg10 = 0;
    st.move = MoveStatus::Running;  // 指令发出之后，动作处于「进行中」
    st.bucket = BucketStatus::Moving;
    sink.sm = &sm;
    sm.begin();
  }

  /** @brief 推进一个周期（20 ms）。 */
  void tick() {
    now_ms += 20;
    sm.update(now_ms, st, sink);
  }

  /**
   * @brief 推进一段时间。
   * @param[in] ms 时间，单位 ms，应该是 20 的整数倍。
   */
  void run(uint32_t ms) {
    for (uint32_t i = 0; i < ms / 20; ++i) tick();
  }

  /** @brief 上电并运行到待命状态（状态已经进入，进入动作已经执行）。 */
  void toStandby() {
    tick();  // INIT → SELF_CHECK
    tick();  // 进入 SELF_CHECK
    ++st.range_raw.t_ms;  // 收到新的有效样本
    tick();  // SELF_CHECK → STANDBY
    tick();  // 进入 STANDBY
    CHECK_EQ(asInt(RobotState::Standby), asInt(sm.state()));
  }

  /** @brief 在待命状态下启动任务，运行到 GO_TO_B 并发出第一段轨迹的指令。 */
  void start() {
    sm.requestStart();
    tick();  // STANDBY → GO_TO_B
    tick();  // 进入 GO_TO_B，发出第一段的指令
    CHECK_EQ(asInt(RobotState::GoToB), asInt(sm.state()));
  }

  /**
   * @brief 让当前状态的轨迹段全部「完成」，直到离开这个状态。
   * @param[in] state 要离开的状态。
   */
  void finishTrajectory(RobotState state) {
    for (int i = 0; i < 20 && sm.state() == state; ++i) {
      st.move = MoveStatus::Done;
      tick();
    }
  }

  /**
   * @brief 进入对位状态并让距离到位，直到离开这个状态。
   * @param[in] state 对位状态（ALIGN_B 或 ALIGN_C）。
   * @param[in] target 目标距离，单位 mm。
   */
  void finishAlign(RobotState state, uint16_t target) {
    tick();  // 进入对位状态
    CHECK_EQ(asInt(state), asInt(sm.state()));
    st.range_mean_mm = target;
    for (int i = 0; i < 20 && sm.state() == state; ++i) tick();
  }

  /**
   * @brief 让动作序列的每一步都立即「完成」，直到离开这个状态。
   * @param[in] state 动作序列状态（SCOOP 或 DUMP）。
   */
  void finishSequence(RobotState state) {
    for (int i = 0; i < 40 && sm.state() == state; ++i) {
      st.move = MoveStatus::Done;
      st.bucket = BucketStatus::Done;
      tick();
    }
  }
};

/** @brief 运行中的状态以及它们对应的超时配置项。 */
struct RunningState {
  RobotState state;  ///< 运行状态
  cfg::Id timeout;   ///< 对应的超时配置项
};
const RunningState kRunning[] = {
    {RobotState::GoToB, cfg::Id::tmo_goto_b_ms},   {RobotState::AlignB, cfg::Id::tmo_align_b_ms},
    {RobotState::Scoop, cfg::Id::tmo_scoop_ms},    {RobotState::GoToC, cfg::Id::tmo_goto_c_ms},
    {RobotState::AlignC, cfg::Id::tmo_align_c_ms}, {RobotState::Dump, cfg::Id::tmo_dump_ms},
    {RobotState::Return, cfg::Id::tmo_return_ms},
};

}  // namespace

// ---------------------------------------------------------------------------
// 状态表
// ---------------------------------------------------------------------------
TEST(mission, every_state_has_one_row) {
  int rows = 0;
  for (int s = asInt(RobotState::Init); s <= asInt(RobotState::Fault); ++s) {
    const MissionRow* row = MissionStateMachine::row(static_cast<RobotState>(s));
    CHECK(row != 0);
    if (row == 0) continue;
    ++rows;
    CHECK_EQ(s, asInt(row->state));
    // 结束和故障状态没有周期动作，其他状态都有
    RobotState state = static_cast<RobotState>(s);
    bool terminal = state == RobotState::Fault || state == RobotState::Finished;
    CHECK(terminal ? row->onTick == 0 : row->onTick != 0);
  }
  CHECK_EQ(asInt(RobotState::Fault) + 1, rows);
  // 待命、结束和故障状态没有超时，运行中的状态都有超时
  for (const RunningState& r : kRunning) CHECK(MissionStateMachine::row(r.state)->timeout == r.timeout);
  CHECK(MissionStateMachine::row(RobotState::Standby)->timeout == cfg::Id::Count);
  CHECK(MissionStateMachine::row(RobotState::Finished)->timeout == cfg::Id::Count);
  CHECK(MissionStateMachine::row(RobotState::Fault)->timeout == cfg::Id::Count);
}

// ---------------------------------------------------------------------------
// 按状态表逐条验证迁移
// ---------------------------------------------------------------------------
TEST(mission, init_then_selfcheck) {
  SmRig r;
  CHECK_EQ(asInt(RobotState::Init), asInt(r.sm.state()));
  r.tick();  // 初始化完成 → SELF_CHECK
  CHECK_EQ(asInt(RobotState::SelfCheck), asInt(r.sm.state()));
  r.tick();  // 进入自检：电机停止，等待有效的距离样本
  CHECK_EQ(CmdType::StopMotion, r.sink.lastType);
  // 还没有新的样本：停留在自检状态
  r.run(200);
  CHECK_EQ(asInt(RobotState::SelfCheck), asInt(r.sm.state()));
}

TEST(mission, selfcheck_passes_with_a_valid_sample) {
  SmRig r;
  r.tick();
  r.tick();
  ++r.st.range_raw.t_ms;  // 收到新的有效样本
  r.tick();
  CHECK_EQ(asInt(RobotState::Standby), asInt(r.sm.state()));
  r.tick();  // 进入待命：工作臂转到行驶姿态
  CHECK_EQ(CmdType::BucketMoveTo, r.sink.lastType);
  CHECK_EQ(static_cast<int32_t>(PoseId::Travel), r.sink.lastArg0);
}

TEST(mission, selfcheck_does_not_pass_with_an_invalid_sample) {
  SmRig r;
  r.tick();
  r.tick();
  ++r.st.range_raw.t_ms;
  r.st.range_raw.quality = RangeQuality::NoEcho;  // 新样本无效
  r.run(200);
  CHECK_EQ(asInt(RobotState::SelfCheck), asInt(r.sm.state()));
}

TEST(mission, standby_waits_for_start) {
  SmRig r;
  r.toStandby();
  r.run(60000);  // 待命状态没有超时
  CHECK_EQ(asInt(RobotState::Standby), asInt(r.sm.state()));
  CHECK_EQ(asInt(ErrorCode::None), asInt(r.sink.raised));

  r.sm.requestStart();
  r.tick();
  CHECK_EQ(asInt(RobotState::GoToB), asInt(r.sm.state()));
  r.tick();
  CHECK(r.sm.running());
}

TEST(mission, start_is_ignored_outside_standby) {
  SmRig r;  // 还在 INIT 状态
  r.sm.requestStart();
  r.run(100);
  CHECK_EQ(asInt(RobotState::SelfCheck), asInt(r.sm.state()));
}

TEST(mission, full_transition_sequence_single_batch) {
  SmRig r;
  cfg::set(cfg::Id::mission_batches, 1);  // 只收集、投放一批
  osa::reset();  // 清空事件队列，下面检查进入各状态时发出的事件
  r.toStandby();
  r.start();
  CHECK_EQ(CmdType::DriveStraight, r.sink.lastType);
  CHECK_EQ(cfg::kTrajAtoB[0].a, r.sink.lastArg0);  // 从 Start Zone 出发

  // 轨迹的最后一段完成 → ALIGN_B
  r.finishTrajectory(RobotState::GoToB);
  // 对位：距离已经在死区内，所以输出 0 车速，接着发出停车指令
  r.tick();
  CHECK_EQ(asInt(RobotState::AlignB), asInt(r.sm.state()));
  CHECK_EQ(CmdType::DriveOpenLoop, r.sink.lastType);
  r.st.range_mean_mm = static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm));
  r.st.range_mean_valid = true;
  r.tick();
  CHECK_EQ(0, r.sink.lastArg0);
  r.tick();
  CHECK_EQ(CmdType::StopMotion, r.sink.lastType);
  r.run(80);  // 停稳并确认距离保持在死区内
  CHECK_EQ(asInt(RobotState::Scoop), asInt(r.sm.state()));
  r.tick();  // 进入 SCOOP，发出铲取序列的第一步
  // 铲取序列的第一步：工作臂转到铲取准备姿态
  CHECK_EQ(CmdType::BucketMoveTo, r.sink.lastType);
  CHECK_EQ(1, r.sink.lastArg0);

  // SCOOP → GO_TO_C：B 到 C 的第一段是后退，离开 Dump Zone 的边框
  r.finishSequence(RobotState::Scoop);
  CHECK_EQ(asInt(RobotState::GoToC), asInt(r.sm.state()));
  r.tick();  // 进入 GO_TO_C，发出第一段的指令
  CHECK_EQ(CmdType::DriveStraight, r.sink.lastType);
  CHECK_EQ(-500, r.sink.lastArg0);
  r.st.move = MoveStatus::Done;
  r.tick();
  CHECK_EQ(CmdType::TurnInPlace, r.sink.lastType);  // 第二段：原地转向
  r.finishTrajectory(RobotState::GoToC);

  // ALIGN_C → DUMP
  r.finishAlign(RobotState::AlignC, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_c_mm)));
  CHECK_EQ(asInt(RobotState::Dump), asInt(r.sm.state()));
  r.tick();  // 进入 DUMP

  // DUMP → RETURN：最后一批已经投放，返回 End Zone
  r.finishSequence(RobotState::Dump);
  CHECK_EQ(asInt(RobotState::Return), asInt(r.sm.state()));
  CHECK_EQ(1, r.sm.batchesDone());
  r.tick();  // 进入 RETURN：执行返回 End Zone 的轨迹段表
  CHECK_EQ(CmdType::DriveStraight, r.sink.lastType);
  CHECK_EQ(cfg::kTrajToHome[0].a, r.sink.lastArg0);

  // RETURN → FINISHED
  r.finishTrajectory(RobotState::Return);
  CHECK_EQ(asInt(RobotState::Finished), asInt(r.sm.state()));
  CHECK(!r.sm.running());
  r.tick();  // 执行结束状态的进入动作：电机停止，工作臂回到行驶姿态
  CHECK_EQ(CmdType::BucketMoveTo, r.sink.lastType);
  CHECK_EQ(static_cast<int32_t>(PoseId::Travel), r.sink.lastArg0);
  CHECK_EQ(asInt(ErrorCode::None), asInt(r.sink.raised));

  // 按顺序进入了全部 11 个状态
  std::vector<int> entered;
  uint8_t code = 0;
  int16_t arg = 0;
  while (osa::eventGet(code, arg)) {
    if (code == static_cast<uint8_t>(Event::StateEntered)) entered.push_back(arg);
  }
  const int expected[] = {
      asInt(RobotState::Init),    asInt(RobotState::SelfCheck), asInt(RobotState::Standby),
      asInt(RobotState::GoToB),   asInt(RobotState::AlignB),    asInt(RobotState::Scoop),
      asInt(RobotState::GoToC),   asInt(RobotState::AlignC),    asInt(RobotState::Dump),
      asInt(RobotState::Return),  asInt(RobotState::Finished)};
  CHECK_EQ(11, static_cast<int>(entered.size()));
  for (size_t i = 0; i < entered.size() && i < 11; ++i) CHECK_EQ(expected[i], entered[i]);
}

TEST(mission, dumps_loop_back_to_collect_next_batch) {
  SmRig r;  // 默认计划 2 批
  r.toStandby();
  r.start();
  r.finishTrajectory(RobotState::GoToB);
  r.finishAlign(RobotState::AlignB, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm)));
  r.finishSequence(RobotState::Scoop);
  r.finishTrajectory(RobotState::GoToC);
  r.finishAlign(RobotState::AlignC, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_c_mm)));
  CHECK_EQ(asInt(RobotState::Dump), asInt(r.sm.state()));

  // 第一批投放完成：还有一批，时间也允许，于是回到 GO_TO_B
  r.finishSequence(RobotState::Dump);
  CHECK_EQ(asInt(RobotState::GoToB), asInt(r.sm.state()));
  CHECK_EQ(1, r.sm.batchesDone());
  r.tick();  // 第二批从 Hopper 返回 Dump Zone，不再使用从 Start Zone 出发的轨迹
  CHECK_EQ(cfg::kTrajCToB[0].a, r.sink.lastArg0);

  // 第二批投放完成：计划中的批次都完成了，返回 End Zone
  r.finishTrajectory(RobotState::GoToB);
  r.finishAlign(RobotState::AlignB, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm)));
  r.finishSequence(RobotState::Scoop);
  r.finishTrajectory(RobotState::GoToC);
  r.finishAlign(RobotState::AlignC, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_c_mm)));
  r.finishSequence(RobotState::Dump);
  CHECK_EQ(asInt(RobotState::Return), asInt(r.sm.state()));
  CHECK_EQ(2, r.sm.batchesDone());
}

TEST(mission, no_new_batch_when_time_budget_is_used_up) {
  SmRig r;
  cfg::set(cfg::Id::mission_budget_100ms, 200);  // 预算 20 s
  cfg::set(cfg::Id::batch_time_100ms, 250);      // 一批估计需要 25 s：已经来不及
  r.toStandby();
  r.start();
  r.finishTrajectory(RobotState::GoToB);
  r.finishAlign(RobotState::AlignB, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm)));
  r.finishSequence(RobotState::Scoop);
  r.finishTrajectory(RobotState::GoToC);
  r.finishAlign(RobotState::AlignC, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_c_mm)));
  r.finishSequence(RobotState::Dump);
  // 时间预算不够再收集一批：直接返回 End Zone
  CHECK_EQ(asInt(RobotState::Return), asInt(r.sm.state()));
  CHECK_EQ(1, r.sm.batchesDone());
}

TEST(mission, mission_time_limit_is_a_fault) {
  SmRig r;
  cfg::set(cfg::Id::mission_limit_100ms, 100);  // 硬限 10 s
  r.toStandby();
  r.start();
  r.run(9800);  // 轨迹一直没有完成
  CHECK_EQ(asInt(ErrorCode::None), asInt(r.sink.raised));
  CHECK_EQ(asInt(RobotState::GoToB), asInt(r.sm.state()));
  r.run(400);
  CHECK_EQ(asInt(ErrorCode::MissionTimeLimit), asInt(r.sink.raised));
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.sm.state()));
}

TEST(mission, mission_time_is_zero_before_start) {
  SmRig r;
  r.toStandby();
  r.run(5000);
  CHECK_EQ(0u, r.sm.missionElapsedMs(r.now_ms));
  r.start();
  CHECK(r.sm.missionElapsedMs(r.now_ms) > 0u);
}

TEST(mission, alignment_drives_toward_target) {
  SmRig r;
  r.toStandby();
  r.start();
  r.finishTrajectory(RobotState::GoToB);
  // 距离比目标值大：输出前进的车速
  r.tick();  // 进入 ALIGN_B
  r.st.range_mean_mm = static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm) + 100);
  r.st.range_mean_valid = true;
  r.tick();
  CHECK_EQ(CmdType::DriveOpenLoop, r.sink.lastType);
  CHECK(r.sink.lastArg0 > 0);
  // 距离比目标值小：后退
  r.st.range_mean_mm = static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm) - 100);
  r.st.range_mean_valid = true;
  r.tick();
  CHECK(r.sink.lastArg0 < 0);
}

TEST(mission, every_running_state_times_out) {
  for (const RunningState& r : kRunning) {
    cfg::defaults();
    cfg::set(cfg::Id::mission_batches, 1);  // 只有一批，这样才会经过 RETURN
    SmRig sm;
    cfg::set(r.timeout, 500);  // 最短的时限
    sm.toStandby();
    sm.start();
    // 推进到目标状态：每一步都立即完成，只有目标状态会停留
    int guard = 0;
    while (sm.sm.state() != r.state && guard++ < 500) {
      sm.st.move = MoveStatus::Done;
      sm.st.bucket = BucketStatus::Done;
      sm.st.range_mean_mm = static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm));
    sm.st.range_mean_valid = true;
      sm.tick();
    }
    CHECK_EQ(asInt(r.state), asInt(sm.sm.state()));
    sm.st.move = MoveStatus::Running;  // 动作一直没有完成
    sm.st.bucket = BucketStatus::Moving;
    // 对位状态下距离要停在死区之外，否则会进入下一个状态
    sm.st.range_mean_mm = static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm) + 100);
    sm.st.range_mean_valid = true;
    sm.run(600);  // 停留时间超过时限
    CHECK_EQ(asInt(ErrorCode::StateTimeout), asInt(sm.sink.raised));
    CHECK_EQ(asInt(RobotState::Fault), asInt(sm.sm.state()));
    CHECK_EQ(1, sm.sink.raiseCount);  // 只报告一次
  }
}

TEST(mission, selfcheck_times_out) {
  SmRig r;
  cfg::set(cfg::Id::tmo_selfcheck_ms, 500);
  r.tick();  // → SELF_CHECK
  r.run(600);
  CHECK_EQ(asInt(ErrorCode::SelfCheck), asInt(r.sink.raised));
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.sm.state()));
}

TEST(mission, fault_can_only_be_left_by_reset) {
  SmRig r;
  r.toStandby();
  r.sm.forceFault();
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.sm.state()));
  // 故障状态下：不接受启动，周期计算不发出任何指令
  size_t before = r.sink.commands.size();
  r.sm.requestStart();
  r.run(5000);
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.sm.state()));
  CHECK_EQ(before, r.sink.commands.size());

  r.sm.reset();  // 复位 → SELF_CHECK
  r.tick();      // 进入 SELF_CHECK
  CHECK_EQ(asInt(RobotState::SelfCheck), asInt(r.sm.state()));
  ++r.st.range_raw.t_ms;  // 自检通过
  r.tick();
  CHECK_EQ(asInt(RobotState::Standby), asInt(r.sm.state()));
}

TEST(mission, rejected_command_fails_the_state) {
  SmRig r;
  r.toStandby();
  r.sm.requestStart();
  r.sink.rejectAll = true;  // 互锁或仲裁拒绝了轨迹段的指令
  r.tick();
  r.tick();
  CHECK_EQ(asInt(ErrorCode::MoveTimeout), asInt(r.sink.raised));
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.sm.state()));
}

TEST(mission, move_failure_in_trajectory_is_a_fault) {
  SmRig r;
  r.toStandby();
  r.start();
  r.st.move = MoveStatus::Failed;
  r.tick();
  CHECK_EQ(asInt(ErrorCode::MoveTimeout), asInt(r.sink.raised));
}

TEST(mission, sequence_step_timeout_is_a_fault) {
  SmRig r;
  cfg::set(cfg::Id::seq_step_timeout_ms, 500);
  r.toStandby();
  r.start();
  r.finishTrajectory(RobotState::GoToB);
  r.finishAlign(RobotState::AlignB, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm)));
  r.tick();  // 进入 SCOOP
  CHECK_EQ(asInt(RobotState::Scoop), asInt(r.sm.state()));
  // 工作臂一直没有到位
  r.st.bucket = BucketStatus::Moving;
  r.run(800);
  CHECK_EQ(asInt(ErrorCode::StateTimeout), asInt(r.sink.raised));
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.sm.state()));
}

TEST(mission, sequence_stops_early_when_stuck) {
  SmRig r;
  r.toStandby();
  r.start();
  r.finishTrajectory(RobotState::GoToB);
  r.finishAlign(RobotState::AlignB, static_cast<uint16_t>(cfg::get(cfg::Id::target_range_b_mm)));
  r.tick();  // 进入 SCOOP，发出第 1 步
  // 第 1、2 步是工作臂动作
  r.st.bucket = BucketStatus::Done;
  r.tick();
  r.st.bucket = BucketStatus::Done;
  r.tick();
  // 第 3 步是行驶：车体顶住了障碍，提前结束
  CHECK_EQ(CmdType::DriveStraight, r.sink.lastType);
  size_t before = r.sink.commands.size();
  r.st.stuck = true;
  r.st.move = MoveStatus::Running;
  r.tick();
  // 先停车，然后立即开始第 4 步：举升
  CHECK_EQ(CmdType::StopMotion, r.sink.commands[before].type);
  CHECK_EQ(CmdType::BucketMoveTo, r.sink.lastType);
  CHECK_EQ(2, static_cast<int>(r.sink.commands.size() - before));
}

TEST(mission, abort_returns_to_standby) {
  SmRig r;
  r.toStandby();
  r.start();
  r.sm.abort();
  r.tick();
  CHECK_EQ(asInt(RobotState::Standby), asInt(r.sm.state()));
  CHECK_EQ(asInt(ErrorCode::None), asInt(r.sink.raised));
  // 中止之后可以重新启动，批次从 0 开始
  r.start();
  CHECK_EQ(0, r.sm.batchesDone());
}

// ---------------------------------------------------------------------------
// 轨迹段执行器和动作序列执行器
// ---------------------------------------------------------------------------
TEST(trajectory, segments_are_issued_in_order) {
  cfg::defaults();
  const cfg::TrajSeg segs[] = {
      {cfg::SegKind::Straight, 500, 0, cfg::Id::max_speed_mm_s, cfg::Id::Count},
      {cfg::SegKind::Turn, 900, 0, cfg::Id::max_turn_rate_deg_s, cfg::Id::Count},
      {cfg::SegKind::Arc, -450, 300, cfg::Id::scoop_speed_mm_s, cfg::Id::Count},
  };
  TrajectoryRunner t;
  FakeSink sink;
  RobotStatus st;
  memset(&st, 0, sizeof(st));

  t.start(segs, 3);
  CHECK(t.running());
  CHECK_EQ(0, t.update(0, st, sink, CmdSource::Mission));
  CHECK_EQ(CmdType::DriveStraight, sink.lastType);
  CHECK_EQ(500, sink.lastArg0);
  CHECK_EQ(cfg::get(cfg::Id::max_speed_mm_s), sink.lastArg1);
  // 行驶还没有完成
  st.move = MoveStatus::Running;
  CHECK_EQ(0, t.update(20, st, sink, CmdSource::Mission));
  CHECK_EQ(1, static_cast<int>(sink.commands.size()));

  st.move = MoveStatus::Done;
  t.update(40, st, sink, CmdSource::Mission);
  CHECK_EQ(CmdType::TurnInPlace, sink.lastType);
  CHECK_EQ(900, sink.lastArg0);
  CHECK_EQ(cfg::get(cfg::Id::max_turn_rate_deg_s), sink.lastArg1);

  st.move = MoveStatus::Done;
  t.update(60, st, sink, CmdSource::Mission);
  CHECK_EQ(CmdType::DriveArc, sink.lastType);
  CHECK_EQ(-450, sink.lastArg0);
  CHECK_EQ(300, sink.lastArg1);
  CHECK_EQ(cfg::get(cfg::Id::scoop_speed_mm_s), sink.lastArg2);

  st.move = MoveStatus::Done;
  CHECK_EQ(1, t.update(80, st, sink, CmdSource::Mission));
  CHECK(!t.running());
  CHECK_EQ(3, static_cast<int>(sink.commands.size()));
}

TEST(trajectory, segment_to_range_waits_for_wall) {
  cfg::defaults();
  const cfg::TrajSeg segs[] = {
      {cfg::SegKind::ToRange, 0, 0, cfg::Id::scoop_speed_mm_s, cfg::Id::target_range_b_mm},
  };
  TrajectoryRunner t;
  FakeSink sink;
  RobotStatus st;
  memset(&st, 0, sizeof(st));
  t.start(segs, 1);
  CHECK(t.wallTarget() == cfg::Id::target_range_b_mm);
  t.update(0, st, sink, CmdSource::Mission);
  CHECK_EQ(CmdType::DriveOpenLoop, sink.lastType);
  CHECK_EQ(cfg::get(cfg::Id::scoop_speed_mm_s), sink.lastArg0);

  st.move = MoveStatus::Running;
  t.update(20, st, sink, CmdSource::Mission);  // 还没有到达墙面
  CHECK(t.running());
  st.wall_reached = true;
  CHECK_EQ(1, t.update(40, st, sink, CmdSource::Mission));
  CHECK_EQ(CmdType::StopMotion, sink.lastType);
  CHECK(t.wallTarget() == cfg::Id::Count);
}

TEST(trajectory, interrupted_move_fails) {
  cfg::defaults();
  TrajectoryRunner t;
  FakeSink sink;
  RobotStatus st;
  memset(&st, 0, sizeof(st));
  t.start(cfg::kTrajAtoB, cfg::kTrajAtoBCount);
  t.update(0, st, sink, CmdSource::Mission);
  st.move = MoveStatus::Idle;  // 行驶被别的指令打断
  CHECK_EQ(-1, t.update(20, st, sink, CmdSource::Mission));
  CHECK(!t.running());
}

TEST(sequence, steps_are_issued_and_completed) {
  cfg::defaults();
  Sequencer s;
  FakeSink sink;
  RobotStatus st;
  memset(&st, 0, sizeof(st));
  CHECK(s.start(static_cast<uint8_t>(SequenceId::Scoop)));
  CHECK(s.running());
  CHECK_EQ(0, s.update(0, st, sink, CmdSource::Console));
  CHECK_EQ(CmdType::BucketMoveTo, sink.lastType);
  CHECK_EQ(static_cast<int32_t>(PoseId::ScoopReady), sink.lastArg0);
  st.bucket = BucketStatus::Moving;
  s.update(20, st, sink, CmdSource::Console);  // 还没有到位
  CHECK_EQ(1, static_cast<int>(sink.commands.size()));
  st.bucket = BucketStatus::Done;
  s.update(40, st, sink, CmdSource::Console);
  CHECK_EQ(static_cast<int32_t>(PoseId::ScoopDown), sink.lastArg0);

  st.bucket = BucketStatus::Done;
  s.update(60, st, sink, CmdSource::Console);  // 第 3 步：低速前进
  CHECK_EQ(CmdType::DriveStraight, sink.lastType);
  CHECK_EQ(cfg::kSeqScoop[2].dist, sink.lastArg0);
  CHECK_EQ(cfg::get(cfg::Id::scoop_speed_mm_s), sink.lastArg1);

  st.move = MoveStatus::Done;
  s.update(80, st, sink, CmdSource::Console);
  CHECK_EQ(static_cast<int32_t>(PoseId::Lift), sink.lastArg0);
  st.bucket = BucketStatus::Done;
  s.update(100, st, sink, CmdSource::Console);
  CHECK_EQ(static_cast<int32_t>(PoseId::Carry), sink.lastArg0);
  st.bucket = BucketStatus::Done;
  CHECK_EQ(1, s.update(120, st, sink, CmdSource::Console));
  CHECK(!s.running());
}

TEST(sequence, unknown_sequence_is_refused) {
  cfg::defaults();
  Sequencer s;
  CHECK(!s.start(7));
  CHECK(!s.running());
}

TEST(sequence, step_timeout) {
  cfg::defaults();
  cfg::set(cfg::Id::seq_step_timeout_ms, 500);
  Sequencer s;
  FakeSink sink;
  RobotStatus st;
  memset(&st, 0, sizeof(st));
  s.start(static_cast<uint8_t>(SequenceId::Dump));
  s.update(0, st, sink, CmdSource::Console);
  st.bucket = BucketStatus::Moving;
  CHECK_EQ(0, s.update(400, st, sink, CmdSource::Console));  // 这一步从 400 ms 开始计时
  CHECK_EQ(-1, s.update(1000, st, sink, CmdSource::Console));
  CHECK(!s.running());
}

TEST(sequence, rejected_command_fails) {
  cfg::defaults();
  Sequencer s;
  FakeSink sink;
  sink.rejectAll = true;
  RobotStatus st;
  memset(&st, 0, sizeof(st));
  s.start(static_cast<uint8_t>(SequenceId::Dump));
  CHECK_EQ(-1, s.update(0, st, sink, CmdSource::Console));
}

// ---------------------------------------------------------------------------
// 整车模拟：完整任务
// ---------------------------------------------------------------------------

/**
 * @brief 运行一次完整任务，记录经过的状态，直到结束或出故障。
 * @param[in,out] r 整车环境，已经处于待命状态。
 * @param[out] visited 依次经过的状态（连续重复的只记录一次）。
 * @return 在时间限制内到达 FINISHED 时返回 true。
 */
bool runMission(RobotRig& r, std::vector<int>& visited) {
  CHECK(r.command(CmdType::StartMission));
  for (uint32_t i = 0; i < 110000; ++i) {
    r.step();
    if (visited.empty() || visited.back() != asInt(r.state())) visited.push_back(asInt(r.state()));
    if (r.hasFault()) return false;
    if (r.state() == RobotState::Finished) return true;
  }
  return false;
}

TEST(mission_sim, full_mission_with_one_batch) {
  RobotRig r;
  cfg::set(cfg::Id::mission_batches, 1);
  CHECK(r.toStandby());

  std::vector<int> visited;
  CHECK(runMission(r, visited));  // 在时间限制内完成了任务
  CHECK(!r.hasFault());

  const int expected[] = {asInt(RobotState::Standby), asInt(RobotState::GoToB), asInt(RobotState::AlignB),
                          asInt(RobotState::Scoop),  asInt(RobotState::GoToC), asInt(RobotState::AlignC),
                          asInt(RobotState::Dump),   asInt(RobotState::Return), asInt(RobotState::Finished)};
  CHECK_EQ(9, static_cast<int>(visited.size()));
  for (size_t i = 0; i < visited.size() && i < 9; ++i) CHECK_EQ(expected[i], visited[i]);

  // 场地是一块 1400 mm × 1400 mm 的矩形。目标距离是从超声波传感器量到墙面的，
  // 传感器在车体中心前方 130 mm，所以收集位置在 x = 1400 − 200 − 130 = 1070 mm；
  // 再前进 150 mm 收集；到 Hopper 之前先后退 500 mm，所以投放位置在 x ≈ 722 mm、y = 1070 mm；
  // 最后沿原路退回 End Zone（y ≈ 70 mm）。
  Pose p = r.status().pose;
  CHECK_NEAR(713.0, p.x_mm, 30.0);
  CHECK_NEAR(99.0, p.y_mm, 30.0);
  CHECK_NEAR(0.0, p.theta_rad * 180.0f / 3.14159265f, 1.0);
  // 结束时电机停止，工作臂回到行驶姿态
  CHECK_EQ(0, r.left.power);
  CHECK_EQ(0, r.right.power);
  CHECK_EQ(0, r.status().joints[0]);
  CHECK_EQ(1, r.status().batches_done);
  CHECK(r.status().mission_elapsed_ms > 0);

  // 任务完成事件由串口任务取走并以文字形式输出
  CHECK(r.serial.tx.find("event MISSION_DONE") != std::string::npos);
}

TEST(mission_sim, full_mission_with_two_batches) {
  RobotRig r;  // 默认计划 2 批
  CHECK(r.toStandby());

  std::vector<int> visited;
  CHECK(runMission(r, visited));
  CHECK(!r.hasFault());

  // SCOOP～DUMP 循环了两次，最后经过 RETURN 到达 FINISHED
  const int expected[] = {
      asInt(RobotState::Standby), asInt(RobotState::GoToB),  asInt(RobotState::AlignB), asInt(RobotState::Scoop),
      asInt(RobotState::GoToC),   asInt(RobotState::AlignC), asInt(RobotState::Dump),
      asInt(RobotState::GoToB),   asInt(RobotState::AlignB), asInt(RobotState::Scoop),  asInt(RobotState::GoToC),
      asInt(RobotState::AlignC),  asInt(RobotState::Dump),   asInt(RobotState::Return), asInt(RobotState::Finished)};
  CHECK_EQ(15, static_cast<int>(visited.size()));
  for (size_t i = 0; i < visited.size() && i < 15; ++i) CHECK_EQ(expected[i], visited[i]);
  CHECK_EQ(2, r.status().batches_done);
  // 在任务总时间的硬限之内完成
  CHECK(r.status().mission_elapsed_ms < 110000u);
  Pose p = r.status().pose;
  CHECK_NEAR(713.0, p.x_mm, 30.0);
  CHECK_NEAR(99.0, p.y_mm, 30.0);
}

TEST(mission_sim, fault_in_each_running_state) {
  for (const RunningState& rs : kRunning) {
    RobotRig r;
    cfg::set(cfg::Id::mission_batches, 1);  // 只有一批，这样才会经过 RETURN
    CHECK(r.toStandby());
    CHECK(r.command(CmdType::StartMission));
    CHECK(r.runUntilState(rs.state, 60000));  // 运行到目标状态
    r.api().raiseFault(ErrorCode::SensorLost);

    // 故障停机：电机停止，保持在故障状态
    r.run(500);
    CHECK_EQ(asInt(RobotState::Fault), asInt(r.state()));
    CHECK_EQ(asInt(rs.state), asInt(r.status().fault_state));
    CHECK_EQ(0, r.left.power);
    CHECK_EQ(0, r.right.power);

    // 复位之后可以重新执行任务
    CHECK(r.command(CmdType::ResetFault));
    CHECK(r.toStandby());
    CHECK(r.command(CmdType::StartMission));
    CHECK(r.runUntilState(RobotState::GoToB, 1000));
  }
}

TEST(mission_sim, stop_aborts_from_each_running_state) {
  for (const RunningState& rs : kRunning) {
    RobotRig r;
    cfg::set(cfg::Id::mission_batches, 1);
    CHECK(r.toStandby());
    CHECK(r.command(CmdType::StartMission));
    CHECK(r.runUntilState(rs.state, 60000));
    CHECK(r.command(CmdType::StopMotion));
    CHECK_EQ(asInt(RobotState::Standby), asInt(r.state()));
    CHECK(!r.hasFault());
    r.run(500);
    CHECK_EQ(0, r.status().target_v_mm_s);
  }
}

TEST(mission_sim, state_timeout_in_full_system) {
  RobotRig r;
  CHECK(r.toStandby());
  cfg::set(cfg::Id::tmo_goto_b_ms, 1000);  // 行驶到 Dump Zone 需要 4 s 以上
  CHECK(r.command(CmdType::StartMission));
  r.run(3000);
  CHECK_EQ(asInt(RobotState::Fault), asInt(r.state()));
  CHECK_EQ(asInt(ErrorCode::StateTimeout), asInt(r.fault()));
  CHECK_EQ(asInt(RobotState::GoToB), asInt(r.status().fault_state));
  CHECK_EQ(0, r.left.power);
}
