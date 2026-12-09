/**
 * @file src/app/mission/mission_sm.cpp
 * @brief 任务状态机实现：状态表、轨迹段执行和动作序列执行。
 */
#include "app/mission/mission_sm.h"

#include "config/calib.h"
#include "config/config.h"
#include "osa/osa.h"

namespace {

// 距离对位：距离进入死区后，连续若干个周期保持稳定才算到位
const uint8_t kSettleCycles = 3;

typedef MissionCtx Ctx;  // 状态表中的动作函数都使用这个上下文

}  // namespace

// ---------------------------------------------------------------------------
// TrajectoryRunner
// ---------------------------------------------------------------------------
void TrajectoryRunner::start(const cfg::TrajSeg* segs, uint8_t count) {
  segs_ = segs;
  count_ = count;
  index_ = 0;
  issued_ = false;
  running_ = count > 0;
}

void TrajectoryRunner::cancel() {
  running_ = false;
  segs_ = 0;
}

cfg::Id TrajectoryRunner::wallTarget() const {
  if (!running_ || index_ >= count_) return cfg::Id::Count;
  return segs_[index_].kind == cfg::SegKind::ToRange ? segs_[index_].end_range : cfg::Id::Count;
}

int8_t TrajectoryRunner::update(uint32_t now_ms, const RobotStatus& st, CommandSink& sink,
                                CmdSource source) {
  (void)now_ms;
  if (!running_) return 1;
  while (true) {
    if (index_ >= count_) {
      running_ = false;
      return 1;
    }
    const cfg::TrajSeg& seg = segs_[index_];

    if (!issued_) {
      // 发出这一段的行驶指令。指令被拒绝（互锁、故障）时执行失败。
      int32_t speed = cfg::get(seg.speed);
      Command cmd = {CmdType::DriveOpenLoop, source, {speed, 0, 0, 0}};
      switch (seg.kind) {
        case cfg::SegKind::Straight:
          cmd.type = CmdType::DriveStraight;
          cmd.arg[0] = seg.a;
          cmd.arg[1] = speed;
          break;
        case cfg::SegKind::Turn:
          cmd.type = CmdType::TurnInPlace;
          cmd.arg[0] = seg.a;
          cmd.arg[1] = speed;
          break;
        case cfg::SegKind::Arc:
          cmd.type = CmdType::DriveArc;
          cmd.arg[0] = seg.a;
          cmd.arg[1] = seg.b;
          cmd.arg[2] = speed;
          break;
        case cfg::SegKind::ToRange:
        default:
          break;  // DriveOpenLoop
      }
      CommandResult result;
      if (!sink.command(cmd, result)) {
        running_ = false;
        return -1;
      }
      issued_ = true;
      return 0;
    }

    if (seg.kind == cfg::SegKind::ToRange) {
      // 结束条件：测距达到目标值
      if (!st.wall_reached) return 0;
      Command stop = {CmdType::StopMotion, source, {0, 0, 0, 0}};
      CommandResult result;
      sink.command(stop, result);
      running_ = false;
      return 1;
    }

    // 结束条件：按里程推算的距离到位
    if (st.move == MoveStatus::Done) {
      ++index_;
      issued_ = false;
      continue;  // 立即开始下一段
    }
    if (st.move == MoveStatus::Failed || st.move == MoveStatus::Idle) {
      running_ = false;  // 行驶失败，或者被别的指令打断
      return -1;
    }
    return 0;
  }
}

// ---------------------------------------------------------------------------
// Sequencer
// ---------------------------------------------------------------------------
bool Sequencer::start(uint8_t seq_id) {
  if (seq_id == static_cast<uint8_t>(SequenceId::Scoop)) {
    steps_ = cfg::kSeqScoop;
    count_ = cfg::kSeqScoopCount;
  } else if (seq_id == static_cast<uint8_t>(SequenceId::Dump)) {
    steps_ = cfg::kSeqDump;
    count_ = cfg::kSeqDumpCount;
  } else {
    return false;
  }
  index_ = 0;
  issued_ = false;
  armed_ = false;
  return true;
}

void Sequencer::cancel() { steps_ = 0; }

int8_t Sequencer::update(uint32_t now_ms, const RobotStatus& st, CommandSink& sink, CmdSource source) {
  if (steps_ == 0) return 1;
  while (true) {
    if (index_ >= count_) {
      steps_ = 0;  // 全部步骤完成
      return 1;
    }
    const cfg::SeqStep& step = steps_[index_];

    if (!issued_) {
      // 发出这一步的指令
      if (step.kind == cfg::SeqStepKind::BucketPose) {
        Command cmd = {CmdType::BucketMoveTo, source, {step.pose, 0, 0, 0}};
        CommandResult result;
        if (!sink.command(cmd, result)) {
          steps_ = 0;
          return -1;
        }
      } else if (step.kind == cfg::SeqStepKind::Drive) {
        int32_t distance = step.dist;
        if ((step.flags & cfg::kStepUseCalScoop) != 0 && cal::valid(cal::Category::ArmScoop)) {
          distance = cal::get(cal::Id::arm_scoop_forward_mm);
        }
        Command cmd = {CmdType::DriveStraight, source, {distance, cfg::get(step.speed), 0, 0}};
        CommandResult result;
        if (!sink.command(cmd, result)) {
          steps_ = 0;
          return -1;
        }
      }
      issued_ = true;
      armed_ = true;  // 起始时刻在下一次 update() 时确定
      return 0;
    }

    // 这一步的起始时刻
    if (armed_) {
      armed_ = false;
      step_start_ms_ = now_ms;
    }
    // 每一步都有超时
    if (now_ms - step_start_ms_ > static_cast<uint32_t>(cfg::get(cfg::Id::seq_step_timeout_ms))) {
      steps_ = 0;
      return -1;
    }

    bool failed = false;
    bool done = false;
    switch (step.kind) {
      case cfg::SeqStepKind::BucketPose:
        // 完成条件：工作臂到位
        done = st.bucket == BucketStatus::Done;
        failed = st.bucket == BucketStatus::Failed;
        break;
      case cfg::SeqStepKind::Drive:
        // 完成条件：行驶完成，或者顶住障碍
        done = st.move == MoveStatus::Done ||
               ((step.flags & cfg::kStepUntilStuck) != 0 && st.stuck);
        failed = st.move == MoveStatus::Failed || st.move == MoveStatus::Idle;
        if (done && st.stuck) {
          Command stop = {CmdType::StopMotion, source, {0, 0, 0, 0}};
          CommandResult result;
          sink.command(stop, result);
        }
        break;
      case cfg::SeqStepKind::Wait:
      default:
        done = now_ms - step_start_ms_ >= static_cast<uint32_t>(step.dist);
        break;
    }

    if (failed) {
      steps_ = 0;
      return -1;
    }
    if (!done) return 0;

    ++index_;
    issued_ = false;
    // 立即开始下一步（循环回到发出指令的地方）
  }
}

// ---------------------------------------------------------------------------
// MissionStateMachine：状态表
// ---------------------------------------------------------------------------
namespace {

const char* const kNames[] = {"INIT",     "SELF_CHECK", "STANDBY", "GO_TO_B",  "ALIGN_B",
                              "SCOOP",     "GO_TO_C",    "ALIGN_C", "DUMP",     "RETURN",
                              "FINISHED",  "FAULT"};

/**
 * @brief 以任务流程的身份发出一条指令，并忽略执行结果。
 * @param[in] sink 指令出口。
 * @param[in] type 指令类型。
 * @param[in] a 第一个参数。
 * @param[in] b 第二个参数。
 */
void send(CommandSink& sink, CmdType type, int32_t a = 0, int32_t b = 0) {
  Command cmd = {type, CmdSource::Mission, {a, b, 0, 0}};
  CommandResult result;
  sink.command(cmd, result);
}

}  // namespace

const MissionRow* MissionStateMachine::table() {
  typedef MissionStateMachine M;
  // 「状态 + 事件 → 动作 + 下一状态」的迁移表。
  // 每个状态有进入动作、周期动作和超时时间；周期动作把 ctx.next 设为其他值来切换状态。
  // 任何运行状态的超时和故障出口由 update() 统一处理。
  static const MissionRow kRows[] = {
      // 状态            超时                       进入动作             周期动作
      {RobotState::Init, cfg::Id::tmo_init_ms, 0, &M::tickInit},
    {RobotState::SelfCheck, cfg::Id::tmo_selfcheck_ms, &M::enterSelfCheck, &M::tickSelfCheck},
    {RobotState::Standby, cfg::Id::Count, &M::enterStandby, &M::tickStandby},
    {RobotState::GoToB, cfg::Id::tmo_goto_b_ms, &M::enterTrajectory, &M::tickTrajectory},
    {RobotState::AlignB, cfg::Id::tmo_align_b_ms, &M::enterAlign, &M::tickAlign},
    {RobotState::Scoop, cfg::Id::tmo_scoop_ms, &M::enterSequence, &M::tickSequence},
    {RobotState::GoToC, cfg::Id::tmo_goto_c_ms, &M::enterTrajectory, &M::tickTrajectory},
    {RobotState::AlignC, cfg::Id::tmo_align_c_ms, &M::enterAlign, &M::tickAlign},
    {RobotState::Dump, cfg::Id::tmo_dump_ms, &M::enterSequence, &M::tickSequence},
    {RobotState::Return, cfg::Id::tmo_return_ms, &M::enterTrajectory, &M::tickTrajectory},
    {RobotState::Finished, cfg::Id::Count, &M::enterFinished, 0},
    {RobotState::Fault, cfg::Id::Count, 0, 0},
  };
  return kRows;
}


const MissionRow* MissionStateMachine::row(RobotState state) {
  const MissionRow* kRows = table();
  // 表中的行按状态的顺序排列，最后一行是 FAULT
  for (uint8_t i = 0; i <= static_cast<uint8_t>(RobotState::Fault); ++i) {
    if (kRows[i].state == state) return &kRows[i];
  }
  return 0;
}

const char* MissionStateMachine::name(RobotState state) {
  uint8_t i = static_cast<uint8_t>(state);
  return i < sizeof(kNames) / sizeof(kNames[0]) ? kNames[i] : "?";
}

// ---------------------------------------------------------------------------
// 各状态的动作
// ---------------------------------------------------------------------------
void MissionStateMachine::tickInit(Ctx& ctx) {
  (void)ctx;
  // 初始化由调度接口在 begin() 中同步完成，工作臂已经处于行驶姿态
  ctx.next = RobotState::SelfCheck;
}

void MissionStateMachine::enterSelfCheck(Ctx& ctx) {
  send(ctx.sink, CmdType::StopMotion);  // 电机保持停止
  selfcheck_raw_ms_ = ctx.st.range_raw.t_ms;
}

void MissionStateMachine::tickSelfCheck(Ctx& ctx) {
  // 【临时改动】跳过传感器自检，无条件进入待命，方便单独调试舵机（22 脚大臂）等外设。
  // 恢复方法：删除下面「临时改动」两行并去掉 #if 0 / #endif，还原原始自检逻辑。
  (void)ctx;
  ctx.next = RobotState::Standby;
  return;
#if 0
  // 收到新的有效距离样本，说明两路超声波工作正常；装有姿态传感器时它也必须工作正常
  bool range_ok = ctx.st.range_raw.quality == RangeQuality::Good && ctx.st.range_raw.t_ms != selfcheck_raw_ms_ &&
                  ctx.st.range_right.quality == RangeQuality::Good;
  if (range_ok && ctx.st.imu_healthy) {
    ctx.next = RobotState::Standby;
  }
  // 没有有效样本时由超时处理，进入 FAULT
#endif
}

void MissionStateMachine::enterStandby(Ctx& ctx) {
  send(ctx.sink, CmdType::StopMotion);
  send(ctx.sink, CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::Travel));
}

void MissionStateMachine::tickStandby(Ctx& ctx) {
  (void)ctx;
  if (start_requested_) {
    start_requested_ = false;
    mission_start_ms_ = ctx.now_ms;
    mission_started_ = true;
    batches_done_ = 0;
    ctx.next = RobotState::GoToB;
  }
}

void MissionStateMachine::enterTrajectory(Ctx& ctx) {
  (void)ctx;
  // 按状态和已经完成的批次选择轨迹段表
  if (state_ == RobotState::GoToB) {
    // 第一批从 Start Zone 出发，之后各批从 Hopper 返回 Dump Zone
    if (batches_done_ == 0) traj_.start(cfg::kTrajAtoB, cfg::kTrajAtoBCount);
    else traj_.start(cfg::kTrajCToB, cfg::kTrajCToBCount);
  } else if (state_ == RobotState::GoToC) {
    traj_.start(cfg::kTrajBtoC, cfg::kTrajBtoCCount);
  } else {
    traj_.start(cfg::kTrajToHome, cfg::kTrajToHomeCount);
  }
}

void MissionStateMachine::tickTrajectory(Ctx& ctx) {
  // 推进轨迹段，最后一段完成后进入下一个状态
  int8_t r = traj_.update(ctx.now_ms, ctx.st, ctx.sink, CmdSource::Mission);
  if (r < 0) {
    ctx.sink.raiseFault(ErrorCode::MoveTimeout);
  } else if (r > 0) {
    if (state_ == RobotState::GoToB) ctx.next = RobotState::AlignB;
    else if (state_ == RobotState::GoToC) ctx.next = RobotState::AlignC;
    else ctx.next = RobotState::Finished;  // 已经回到 System End Zone
  }
}

void MissionStateMachine::enterAlign(Ctx& ctx) {
  (void)ctx;
  align_.setTarget(static_cast<uint16_t>(
      cfg::get(state_ == RobotState::AlignB ? cfg::Id::target_range_b_mm : cfg::Id::target_range_c_mm)));
  align_stopped_ = false;
  settle_count_ = 0;
}

void MissionStateMachine::tickAlign(Ctx& ctx) {
  if (align_stopped_) {
    // 停车后确认距离保持在死区内
    if (ctx.st.v_mm_s > -10 && ctx.st.v_mm_s < 10) ++settle_count_;
    if (settle_count_ >= kSettleCycles) {
      ctx.next = (state_ == RobotState::AlignB) ? RobotState::Scoop : RobotState::Dump;
    }
    return;
  }
  // 距离和相对角对位：输出车速和角速度指令。相对角无效时只做距离对位。
  int16_t v = 0;
  int16_t omega = 0;
  align_.update(ctx.st.angle_valid, ctx.st.range_mean_mm, ctx.st.range_mean_valid, ctx.st.angle_deg10, v, omega);
  send(ctx.sink, CmdType::DriveOpenLoop, v, omega);
  // 在 Hopper 投放位必须确认车头与参考面垂直；在收集位角度无效时也允许继续
  bool require_angle = state_ == RobotState::AlignC;
  if (align_.settled(require_angle)) {
    send(ctx.sink, CmdType::StopMotion);
    align_stopped_ = true;
    settle_count_ = 0;
  }
}

void MissionStateMachine::enterSequence(Ctx& ctx) {
  (void)ctx;
  seq_.start(static_cast<uint8_t>(state_ == RobotState::Scoop ? SequenceId::Scoop : SequenceId::Dump));
}

void MissionStateMachine::tickSequence(Ctx& ctx) {
  int8_t r = seq_.update(ctx.now_ms, ctx.st, ctx.sink, CmdSource::Mission);
  if (r < 0) {
    ctx.sink.raiseFault(ErrorCode::StateTimeout);
  } else if (r > 0) {
    if (state_ == RobotState::Scoop) {
      ctx.next = RobotState::GoToC;
    } else {
      // 一批岩石已经投放：还有批次并且时间允许时再去收集，否则返回 End Zone
      ++batches_done_;
      ctx.next = anotherBatch(ctx.now_ms) ? RobotState::GoToB : RobotState::Return;
    }
  }
}

void MissionStateMachine::enterFinished(Ctx& ctx) {
  // 电机停止，工作臂回到行驶姿态
  send(ctx.sink, CmdType::StopMotion);
  send(ctx.sink, CmdType::BucketMoveTo, static_cast<int32_t>(PoseId::Travel));
}

// ---------------------------------------------------------------------------
// 状态机的推进
// ---------------------------------------------------------------------------
void MissionStateMachine::begin() {
  state_ = RobotState::Init;
  need_enter_ = true;
  start_requested_ = false;
  traj_.cancel();
  seq_.cancel();
}

bool MissionStateMachine::running() const {
  switch (state_) {
    case RobotState::GoToB:
    case RobotState::AlignB:
    case RobotState::Scoop:
    case RobotState::GoToC:
    case RobotState::AlignC:
    case RobotState::Dump:
    case RobotState::Return:
      return true;
    default:
      return false;
  }
}

void MissionStateMachine::transition(RobotState next) {
  state_ = next;
  need_enter_ = true;  // 进入动作在下一次 update() 时执行
}

void MissionStateMachine::requestStart() {
  if (state_ == RobotState::Standby) start_requested_ = true;
}

void MissionStateMachine::abort() {
  // 中止任务，回到待命
  traj_.cancel();
  seq_.cancel();
  start_requested_ = false;
  if (state_ != RobotState::Init && state_ != RobotState::SelfCheck && state_ != RobotState::Fault) {
    transition(RobotState::Standby);
  }
}

void MissionStateMachine::forceFault() {
  traj_.cancel();
  seq_.cancel();
  start_requested_ = false;
  transition(RobotState::Fault);
}

bool MissionStateMachine::anotherBatch(uint32_t now_ms) const {
  if (batches_done_ >= batchesPlanned()) return false;
  // 时间预算：已经用的时间加上一批的估计时间不能超过预算。时间以 100 ms 为单位。
  uint32_t elapsed = (now_ms - mission_start_ms_) / 100;
  return elapsed + static_cast<uint32_t>(cfg::get(cfg::Id::batch_time_100ms)) <=
         static_cast<uint32_t>(cfg::get(cfg::Id::mission_budget_100ms));
}

void MissionStateMachine::reset() {
  if (state_ == RobotState::Fault) transition(RobotState::SelfCheck);
}

void MissionStateMachine::update(uint32_t now_ms, const RobotStatus& st, CommandSink& sink) {
  // 切换到新的状态：执行进入动作
  if (need_enter_) {
    need_enter_ = false;
    since_ms_ = now_ms;
    osa::eventPost(static_cast<uint8_t>(Event::StateEntered), static_cast<int16_t>(state_));
    const MissionRow* r = row(state_);
    if (r != 0 && r->onEnter != 0) {
      MissionCtx ctx = {now_ms, st, sink, state_};
      const RobotState state_before = state_;
      (this->*(r->onEnter))(ctx);
      if (state_ == state_before && ctx.next != state_) {
        transition(ctx.next);
        return;
      }
    }
  }

  const MissionRow* r = row(state_);
  if (r == 0) return;

  // 任务总时间的硬限：超过之后停止，不再执行任何功能（规则要求 120 s 内停止）
  if (mission_started_ && running() &&
      (now_ms - mission_start_ms_) / 100 >= static_cast<uint32_t>(cfg::get(cfg::Id::mission_limit_100ms))) {
    sink.raiseFault(ErrorCode::MissionTimeLimit);
    return;
  }

  // 超时：任一运行状态停留过久都进入 FAULT。时间差用无符号数相减计算。
  if (r->timeout != cfg::Id::Count && now_ms - since_ms_ > static_cast<uint32_t>(cfg::get(r->timeout))) {
    sink.raiseFault(state_ == RobotState::SelfCheck ? ErrorCode::SelfCheck : ErrorCode::StateTimeout);
    return;
  }

  if (r->onTick == 0) return;
  MissionCtx ctx = {now_ms, st, sink, state_};
  const RobotState state_before = state_;
  (this->*(r->onTick))(ctx);
  // 周期动作可能报告了故障（调度接口随即把状态机转到 FAULT），也可能中止了任务。
  // 只有状态没有被改变时，才按周期动作的要求切换到下一个状态。
  if (state_ == state_before && ctx.next != state_) transition(ctx.next);
}
