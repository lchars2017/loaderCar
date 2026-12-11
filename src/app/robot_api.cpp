/**
 * @file src/app/robot_api.cpp
 * @brief 调度接口实现：指令仲裁、互锁、安全检查、故障处理和周期任务。
 */
#include "app/robot_api.h"

#include <math.h>
#include <string.h>

#include "config/calib.h"
#include "control/calibration/arm_calib.h"
#include "config/config.h"
#include "hal/hal.h"
#include "osa/osa.h"

namespace {

const int16_t kTravelPoseTol = 30;  // 认为工作臂处于行驶姿态的容差（0.1°）
const uint16_t kSlowScale = 500;    // 防撞减速时的速度上限（千分比）
const uint8_t kObstacleConfirm = 2;  // 最近连续这么多个样本都太近时紧急停车
const uint16_t kImuLostScale = 500;  // 姿态传感器失效后的速度上限（千分比）
const int32_t kAlignOmegaLimit = 500;   // 对平测试：角速度上限（mrad/s）
const uint32_t kAlignTimeoutMs = 5000;  // 对平测试：对平阶段的最长时间，超时中止不前进

/**
 * @brief 把指令结果标记为拒绝。
 * @param[out] result 要写入的结果。
 * @param[in] reason 拒绝原因。
 */
void reject(CommandResult& result, RejectReason reason) {
  result.accepted = false;
  result.reason = reason;
}

/**
 * @brief 把指令结果标记为接受。
 * @param[out] result 要写入的结果。
 * @return 始终返回 true，便于直接用作函数返回值。
 */
bool accept(CommandResult& result) {
  result.accepted = true;
  result.reason = RejectReason::None;
  return true;
}

/**
 * @brief 判断当前状态是否属于近距离作业。
 * @param[in] state 任务状态。
 * @return 对位、铲取、卸货时返回 true。
 * @note 这些状态下小车本来就要靠近参照物，防撞使用单独的距离阈值。
 */
bool closeRangeState(RobotState state) {
  return state == RobotState::AlignB || state == RobotState::AlignC || state == RobotState::Scoop ||
         state == RobotState::Dump;
}

/**
 * @brief 读取当前状态下的紧急停车距离。
 * @param[in] state 任务状态。
 * @return 距离，单位 mm；近距离作业时使用对位停车距离，否则使用普通停车距离。
 */
uint16_t stopDistance(RobotState state) {
  return static_cast<uint16_t>(
      cfg::get(closeRangeState(state) ? cfg::Id::align_stop_distance_mm : cfg::Id::stop_distance_mm));
}

}  // namespace

// ---------------------------------------------------------------------------
// 初始化
// ---------------------------------------------------------------------------
void RobotApi::begin(uint32_t now_ms) {
  now_ms_ = now_ms;
  mode_ = ControlMode::None;
  fault_ = ErrorCode::None;
  fault_state_ = RobotState::Init;
  last_state_ = RobotState::Init;
  wall_reached_ = false;
  stuck_ = false;
  seq_active_ = false;
  debug_mode_ = DebugMode::None;
  cal_.begin(now_ms);
  mission_.begin();
}

void RobotApi::setRunMode(bool run_mode, bool auto_start) {
  run_mode_ = run_mode;
  auto_start_armed_ = auto_start;
}

// ---------------------------------------------------------------------------
// 指令
// ---------------------------------------------------------------------------
bool RobotApi::command(const Command& cmd, CommandResult& result) {
  // 1. 停止和急停不受仲裁限制，任何指令源发出都立即执行
  if (cmd.type == CmdType::StopMotion || cmd.type == CmdType::Halt) {
    bool mission_running = mission_.running();
    // 任务流程内部的停车指令（对位结束、驶向参照物的段结束）不是中止任务
    if (cmd.source != CmdSource::Mission) {
      mission_.abort();
      seq_active_ = false;
      if (mission_running) mode_ = ControlMode::None;
    }
    debug_mode_ = DebugMode::None;
    bucket_.cancelDebug();
    cal_.abort();
    if (cmd.type == CmdType::Halt) {
      mobility_.halt();
    } else {
      mobility_.stop();
    }
    return accept(result);
  }

  // 2. 复位故障
  if (cmd.type == CmdType::ResetFault) {
    if (cmd.source == CmdSource::External &&
        cfg::get(cfg::Id::external_control_enabled) == 0) {
      reject(result, RejectReason::ExternalDisabled);
      return false;
    }
    if (fault_ == ErrorCode::None) {
      reject(result, RejectReason::BadState);
      return false;
    }
    fault_ = ErrorCode::None;
    mode_ = ControlMode::None;
    seq_active_ = false;
    debug_mode_ = DebugMode::None;
    bucket_.cancelDebug();
    cal_.abort();
    mission_.reset();
    osa::eventPost(static_cast<uint8_t>(Event::FaultCleared), 0);
    return accept(result);
  }

  // 3. 运行模式：串口只能安全停车和复位，不能启动任务或控制外设。
  //    （安全停车和复位已经在上面的第 1、2 步处理并返回。）
  if (run_mode_ && cmd.source == CmdSource::Console) {
    reject(result, RejectReason::NotOwner);
    return false;
  }

  // 4. 有故障没有复位时不接受任何运动指令
  if (fault_ != ErrorCode::None) {
    reject(result, RejectReason::FaultActive);
    return false;
  }

  // 5. 指令源仲裁，然后执行
  if (!authorize(cmd, result)) return false;
  return dispatch(cmd, result);
}

bool RobotApi::authorize(const Command& cmd, CommandResult& result) {
  switch (cmd.source) {
    case CmdSource::Mission:
      // 只有任务流程拥有控制权时，它发出的指令才有效
      if (mode_ != ControlMode::Auto) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      return true;

    case CmdSource::Console:
      // 任务流程正在运行时，手动指令不能打断它
      if (mode_ == ControlMode::Auto && mission_.running()) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      if (mode_ == ControlMode::External) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      // 切换控制模式时先让小车停车
      if (mode_ == ControlMode::External || mode_ == ControlMode::Auto) mobility_.stop();
      mode_ = ControlMode::Manual;
      return true;

    case CmdSource::External:
    default:
      if (cfg::get(cfg::Id::external_control_enabled) == 0) {
        reject(result, RejectReason::ExternalDisabled);
        return false;
      }
      if (mission_.running() || (mode_ == ControlMode::Manual && !mobility_.isIdle())) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      if (mode_ == ControlMode::Manual) mobility_.stop();
      mode_ = ControlMode::External;
      return true;
  }
}

void RobotApi::newMotion() {
  wall_reached_ = false;
  stuck_ = false;
}

bool RobotApi::debugWritesAllowed() const {
  return fault_ == ErrorCode::None && !mission_.running() && !seq_active_ &&
         mission_.state() == RobotState::Standby && mobility_.isIdle() &&
         bucket_.status() != BucketStatus::Moving;
}

void RobotApi::cancelDebugOutput() {
  if (debug_mode_ == DebugMode::MotorOutput) {
    base_.setRawOutput(0, 0);
  } else if (debug_mode_ == DebugMode::OpenLoop || debug_mode_ == DebugMode::AlignTest) {
    mobility_.halt();
  }
  align_drive_started_ = false;
  debug_mode_ = DebugMode::None;
  bucket_.cancelDebug();
}

bool RobotApi::dispatch(const Command& cmd, CommandResult& result) {
  int32_t scoop_speed = cfg::get(cfg::Id::scoop_speed_mm_s);

  // 普通命令开始前取消调试输出，避免原始电机输出绕过底层的速度和姿态互锁。
  // 调试命令和标定命令自己会覆盖输出，不需要先取消。
  if (cmd.type != CmdType::SetMotorOutput && cmd.type != CmdType::SetWheelOutput &&
      cmd.type != CmdType::DriveOpenLoop && cmd.type != CmdType::SetServoPulse &&
      cmd.type != CmdType::Calibrate) {
    cancelDebugOutput();
  }

  switch (cmd.type) {
    // ---- 行驶 ----
    case CmdType::DriveStraight:
    case CmdType::DriveArc:
    case CmdType::DriveOpenLoop: {
      int32_t speed = cmd.type == CmdType::DriveOpenLoop ? cmd.arg[0] : cmd.arg[cmd.type == CmdType::DriveArc ? 2 : 1];
      int32_t magnitude = speed < 0 ? -speed : speed;
      // 互锁：只有工作臂处于行驶姿态（空载）或搬运姿态（载货）时才允许高速行驶。
      // 铲斗放下或举升时只允许低速行驶。
      bool arm_stowed = bucket_.atPose(PoseId::Travel, kTravelPoseTol) ||
                        bucket_.atPose(PoseId::Carry, kTravelPoseTol);
      if (magnitude > scoop_speed && !arm_stowed) {
        reject(result, RejectReason::InterlockArm);
        return false;
      }
      if (cmd.type != CmdType::DriveOpenLoop && mobility_.status() == MoveStatus::Running) {
        reject(result, RejectReason::Busy);
        return false;
      }
      // 开环调试只在待命、空闲时允许
      if (cmd.type == CmdType::DriveOpenLoop && cmd.source == CmdSource::Console && !debugWritesAllowed()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      newMotion();
      MoveStatus s = MoveStatus::Failed;
      if (cmd.type == CmdType::DriveStraight) {
        s = mobility_.driveStraight(cmd.arg[0], static_cast<uint16_t>(cmd.arg[1] < 0 ? 0 : cmd.arg[1]));
      } else if (cmd.type == CmdType::DriveArc) {
        s = mobility_.driveArc(static_cast<int16_t>(cmd.arg[0]), cmd.arg[1], static_cast<uint16_t>(cmd.arg[2] < 0 ? 0 : cmd.arg[2]));
      } else {
        bucket_.cancelDebug();
        mobility_.driveOpenLoop(static_cast<int16_t>(cmd.arg[0]), static_cast<int16_t>(cmd.arg[1]));
        s = MoveStatus::Running;
      }
      if (s != MoveStatus::Running) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      // 控制台开环命令显式给出超时才启用；直接 API 调用（arg[2] == 0）保持原来的持续运行行为
      if (cmd.type == CmdType::DriveOpenLoop && cmd.source == CmdSource::Console && cmd.arg[2] > 0) {
        int32_t timeout = cmd.arg[2];
        if (timeout < 100) timeout = 100;
        if (timeout > 10000) timeout = 10000;
        debug_mode_ = DebugMode::OpenLoop;
        debug_until_ms_ = now_ms_ + static_cast<uint32_t>(timeout);
      }
      return accept(result);
    }

    case CmdType::TurnInPlace:
      if (mobility_.status() == MoveStatus::Running) {
        reject(result, RejectReason::Busy);
        return false;
      }
      newMotion();
      if (mobility_.turnInPlace(static_cast<int16_t>(cmd.arg[0]), static_cast<uint16_t>(cmd.arg[1] < 0 ? 0 : cmd.arg[1])) != MoveStatus::Running) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      return accept(result);

    case CmdType::AlignTest: {
      // 对平测试：先原地转到与墙面垂直，再前进一段距离。只在待命、空闲时由控制台启动。
      if (!debugWritesAllowed()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      align_dist_mm_ = cmd.arg[0] > 0 ? cmd.arg[0] : 200;
      align_speed_mm_s_ = cmd.arg[1] > 0 ? static_cast<uint16_t>(cmd.arg[1]) : 100;
      align_drive_started_ = false;
      align_deadline_ms_ = now_ms_ + kAlignTimeoutMs;
      debug_mode_ = DebugMode::AlignTest;
      return accept(result);
    }

    // ---- 工作臂 ----
    case CmdType::BucketMoveTo:
    case CmdType::BucketMoveCustom: {
      // 互锁：小车正在行驶时不能转动工作臂
      if (base_.targetVMmS() != 0 || base_.vMmS() > scoop_speed || base_.vMmS() < -scoop_speed) {
        reject(result, RejectReason::InterlockSpeed);
        return false;
      }
      if (bucket_.status() == BucketStatus::Moving) {
        reject(result, RejectReason::Busy);
        return false;
      }
      // 时限只对 BucketMoveTo 有效：BucketMoveCustom 的 arg[0..3] 全部是关节角度，时限用默认值
      uint16_t limit = cmd.type == CmdType::BucketMoveTo ? static_cast<uint16_t>(cmd.arg[1] < 0 ? 0 : cmd.arg[1]) : 0;
      bool ok;
      if (cmd.type == CmdType::BucketMoveTo) {
        if (cmd.arg[0] < 0 || cmd.arg[0] >= static_cast<int32_t>(PoseId::Count)) {
          reject(result, RejectReason::BadArgument);
          return false;
        }
        ok = bucket_.moveTo(static_cast<PoseId>(cmd.arg[0]), limit);
      } else {
        BucketPose target;
        bucket_.joints(target);
        for (uint8_t j = 0; j < 4; ++j) {
          if (cmd.arg[j] != kArgKeep) target[j] = static_cast<int16_t>(cmd.arg[j]);
        }
        ok = bucket_.moveToCustom(target, limit);
      }
      if (!ok) {
        reject(result, RejectReason::Busy);
        return false;
      }
      bucket_reported_ = BucketStatus::Moving;
      return accept(result);
    }

    case CmdType::BucketHold:
      bucket_.hold();
      seq_active_ = false;
      return accept(result);

    // ---- 动作序列 ----
    case CmdType::RunSequence:
      // 单独执行动作序列只用于调试，只能在待命状态下进行
      if (seq_active_) {
        reject(result, RejectReason::SequenceActive);
        return false;
      }
      if (!mission_.canStart()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      if (!seq_.start(static_cast<uint8_t>(cmd.arg[0]))) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      seq_active_ = true;
      seq_source_ = cmd.source;
      return accept(result);

    // ---- 配置 ----
    case CmdType::SetParam:
      // 小车运动时不能修改配置
      if (mission_.running() || seq_active_ || !mobility_.isIdle() || bucket_.status() == BucketStatus::Moving) {
        reject(result, RejectReason::BadState);
        return false;
      }
      if (cmd.arg[0] < 0 || cmd.arg[0] >= static_cast<int32_t>(cfg::kCount) ||
          !cfg::set(static_cast<uint8_t>(cmd.arg[0]), cmd.arg[1])) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      return accept(result);

    case CmdType::SaveParams:
      if (!cfg::save() || !cal::save()) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      osa::eventPost(static_cast<uint8_t>(Event::ParamsSaved), 0);
      return accept(result);

    // ---- 手动调试 ----
    case CmdType::CalibrateImu:
      // 校准时小车必须静止
      if (!imu_present_) {
        reject(result, RejectReason::BadState);
        return false;
      }
      if (!calibrateImu()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      return accept(result);

    case CmdType::SetMotorOutput: {
      // 手动直接输出只在待命、空闲时可用，先结束当前的行驶指令
      if (cmd.source != CmdSource::Console) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      if (!debugWritesAllowed()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      bucket_.cancelDebug();
      mobility_.halt();
      base_.setRawOutput(static_cast<int16_t>(cmd.arg[0]), static_cast<int16_t>(cmd.arg[1]));
      int32_t timeout = cmd.arg[2] > 0 ? cmd.arg[2] : cfg::get(cfg::Id::manual_timeout_ms);
      if (timeout < 100) timeout = 100;
      if (timeout > 5000) timeout = 5000;
      debug_mode_ = DebugMode::MotorOutput;
      debug_until_ms_ = now_ms_ + static_cast<uint32_t>(timeout);
      return accept(result);
    }

    case CmdType::SetWheelOutput: {
      // 单轮调试：只允许控制台，在待命、空闲时执行
      if (cmd.source != CmdSource::Console) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      if (!debugWritesAllowed()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      bucket_.cancelDebug();
      mobility_.halt();
      if (!base_.setWheelOutput(static_cast<uint8_t>(cmd.arg[0]),
                                static_cast<int16_t>(cmd.arg[1]))) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      int32_t timeout = cmd.arg[2] > 0 ? cmd.arg[2] : cfg::get(cfg::Id::manual_timeout_ms);
      if (timeout < 100) timeout = 100;
      if (timeout > 5000) timeout = 5000;
      debug_mode_ = DebugMode::MotorOutput;
      debug_until_ms_ = now_ms_ + static_cast<uint32_t>(timeout);
      return accept(result);
    }

    case CmdType::SetServoPulse: {
      // 调试脉宽：只允许控制台，在待命、空闲时执行
      if (cmd.source != CmdSource::Console) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      if (!debugWritesAllowed()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      if (cmd.arg[0] < 0 || cmd.arg[0] >= 4 || cmd.arg[1] < 500 || cmd.arg[1] > 2500) {
        reject(result, RejectReason::BadArgument);
        return false;
      }
      int32_t timeout = cmd.arg[2] > 0 ? cmd.arg[2] : 2000;
      if (timeout < 100) timeout = 100;
      if (timeout > 10000) timeout = 10000;
      cancelDebugOutput();  // 同时取消电机直接输出和旧的舵机调试脉宽
      if (!bucket_.debugPulse(static_cast<uint8_t>(cmd.arg[0]), static_cast<uint16_t>(cmd.arg[1]), now_ms_,
                              static_cast<uint16_t>(timeout))) {
        reject(result, RejectReason::BadState);
        return false;
      }
      return accept(result);
    }

    case CmdType::ResetParams:
      // 恢复默认值：只改 RAM，不写 EEPROM；要求空闲
      if (cmd.source != CmdSource::Console) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      if (mission_.running() || seq_active_ || !mobility_.isIdle() || bucket_.status() == BucketStatus::Moving) {
        reject(result, RejectReason::BadState);
        return false;
      }
      cfg::defaults();
      return accept(result);

    case CmdType::Calibrate: {
      // 标定操作只允许控制台；中止在故障状态下也可用，保存不要求空闲
      if (cmd.source != CmdSource::Console) {
        reject(result, RejectReason::NotOwner);
        return false;
      }
      CalOp op = static_cast<CalOp>(cmd.arg[0]);
      if (op == CalOp::Abort) {
        cal_.abort();
        return accept(result);
      }
      if (op == CalOp::Save) {
        if (!cal::save()) {
          reject(result, RejectReason::BadArgument);
          return false;
        }
        return accept(result);
      }
      if (!debugWritesAllowed()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      switch (op) {
        case CalOp::Set:
          if (cmd.arg[1] < 0 || cmd.arg[1] >= static_cast<int32_t>(cal::kCount) ||
              !cal::set(static_cast<uint8_t>(cmd.arg[1]), cmd.arg[2])) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::Reset:
          cal::reset(static_cast<uint16_t>(cmd.arg[1]));
          return accept(result);
        case CalOp::RangeStart:
          if (!cal_.rangeStart()) {
            reject(result, RejectReason::BadState);
            return false;
          }
          return accept(result);
        case CalOp::RangePoint:
          if (!cal_.rangePoint(static_cast<int16_t>(cmd.arg[1]), static_cast<int16_t>(cmd.arg[2]))) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::RangeSolve:
          if (!cal_.rangeSolve()) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::ImuLevel:
          if (!cal_.imuLevel()) {
            reject(result, RejectReason::BadState);
            return false;
          }
          return accept(result);
        case CalOp::ArmMark:
          if (cmd.arg[1] < 0 || cmd.arg[1] >= 4 ||
              !cal_.armMark(static_cast<uint8_t>(cmd.arg[1]), static_cast<int16_t>(cmd.arg[2]))) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::ArmSolve:
          if (cmd.arg[1] < 0 || cmd.arg[1] >= 4 ||
              !cal_.armSolve(static_cast<uint8_t>(cmd.arg[1]))) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::PoseMark:
          if (!cal_.poseMark(static_cast<PoseId>(cmd.arg[1]), static_cast<uint8_t>(cmd.arg[2]))) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::PoseSave:
          if (!cal_.poseSave(static_cast<PoseId>(cmd.arg[1]))) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::ArmGround:
          if (!cal_.armGround()) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        case CalOp::ScoopSet:
          if (!cal_.scoopSet(static_cast<int16_t>(cmd.arg[1]))) {
            reject(result, RejectReason::BadArgument);
            return false;
          }
          return accept(result);
        default:
          break;
      }
      reject(result, RejectReason::BadArgument);
      return false;
    }

    case CmdType::StartMission:
      // 启动任务：只能在待命状态下。控制权交给任务流程，之后只有它发出的指令有效。
      if (!mission_.canStart() || seq_active_ || cal_.active()) {
        reject(result, RejectReason::BadState);
        return false;
      }
      mobility_.stop();
      mission_.requestStart();
      mode_ = ControlMode::Auto;
      return accept(result);

    default:
      reject(result, RejectReason::BadArgument);
      return false;
  }
}

// ---------------------------------------------------------------------------
// 故障
// ---------------------------------------------------------------------------
// 故障停机的动作：电机停止，舵机保持当前角度（不调用 detach），
// 记录错误码和故障发生时的状态。故障状态保持到复位。
void RobotApi::raiseFault(ErrorCode err) {
  if (fault_ != ErrorCode::None) return;  // 保留第一个故障
  fault_ = err;
  fault_state_ = mission_.state();
  mission_.forceFault();
  seq_active_ = false;
  debug_mode_ = DebugMode::None;
  cal_.abort();
  mobility_.halt();
  bucket_.hold();
  osa::eventPost(static_cast<uint8_t>(Event::FaultRaised), static_cast<int16_t>(err));
}

// ---------------------------------------------------------------------------
// 状态和事件
// ---------------------------------------------------------------------------
RobotStatus RobotApi::status() const {
  RobotStatus st;
  memset(&st, 0, sizeof(st));
  st.mode = mode_;
  st.state = mission_.state();
  st.fault = fault_;
  st.fault_state = fault_state_;
  st.state_age_ms = mission_.stateAgeMs(now_ms_);

  st.v_mm_s = base_.vMmS();
  st.omega_mrad_s = base_.omegaMradS();
  st.target_v_mm_s = base_.targetVMmS();
  st.pose = pose_.pose();
  // 左路的读数供地标检测和防撞使用；对位使用两路的平均距离和相对角
  st.range = stereo_.left();
  st.range_raw = stereo_.leftRaw();
  st.range_right = stereo_.right();
  st.range_sample = stereo_.leftSample();
  st.range_sample_valid = stereo_.leftHasSample();
  st.range_no_echo_count = stereo_.leftNoEchoCount();
  st.range_samples = stereo_.leftSampleCount();
  st.range_sample_right = stereo_.rightSample();
  st.range_sample_right_valid = stereo_.rightHasSample();
  st.range_no_echo_right = stereo_.rightNoEchoCount();
  st.range_samples_right = stereo_.rightSampleCount();
  StereoReading stereo = readStereo(stereo_);
  st.range_mean_mm = stereo.distance_mm;
  st.range_mean_valid = stereo.distance_valid;
  st.angle_deg10 = stereo.angle_deg10;
  st.angle_valid = stereo.angle_valid;
  st.sensor_healthy = stereo_.isHealthy(now_ms_);
  Attitude attitude = attitude_.attitude();
  st.pitch_deg10 = attitude.pitch_deg10;
  st.roll_deg10 = attitude.roll_deg10;
  st.on_ramp = attitude.on_ramp;
  st.heading_from_imu = attitude.imu_used;
  st.imu_healthy = !imu_present_ || attitude_.healthy(now_ms_);
  st.calib_mask = cal::validMask();
  st.calib_dirty = cal::dirty();

  st.move = mobility_.status();
  st.bucket = bucket_.status();
  bucket_.joints(st.joints);
  st.calib_session = static_cast<uint8_t>(cal_.session());
  st.calib_points = cal_.rangePoints();
  st.calib_progress = cal_.progress();
  if (cal::valid(cal::Category::ArmGeom)) {
    float boom = static_cast<float>(cal::get(cal::Id::arm_boom_mm));
    float forearm = static_cast<float>(cal::get(cal::Id::arm_forearm_mm));
    float bucket = static_cast<float>(cal::get(cal::Id::arm_bucket_mm));
    float pivot_x = static_cast<float>(cal::get(cal::Id::arm_pivot_x_mm));
    float pivot_z = static_cast<float>(cal::get(cal::Id::arm_pivot_z_mm));
    ArmTip tip = bucketTipForward(st.joints, boom, forearm, bucket, pivot_x, pivot_z);
    st.arm_tip_x_mm = static_cast<int16_t>(tip.x_mm >= 0.0f ? tip.x_mm + 0.5f : tip.x_mm - 0.5f);
    st.arm_tip_z_mm = static_cast<int16_t>(tip.z_mm >= 0.0f ? tip.z_mm + 0.5f : tip.z_mm - 0.5f);
  }

  st.start_signal = start_signal_;
  st.wall_reached = wall_reached_;
  st.stuck = stuck_;
  st.batches_done = mission_.batchesDone();
  st.batches_planned = mission_.batchesPlanned();
  st.mission_elapsed_ms = mission_.missionElapsedMs(now_ms_);
  return st;
}

bool RobotApi::getEvent(Event& e, int16_t& arg) {
  uint8_t code;
  if (!osa::eventGet(code, arg)) return false;
  e = static_cast<Event>(code);
  return true;
}

// ---------------------------------------------------------------------------
// 周期任务
// ---------------------------------------------------------------------------
void RobotApi::updateMotion(uint32_t now_us) {
  mobility_.update(now_us);
}

void RobotApi::updateBucket(uint32_t now_ms) {
  bucket_.update(now_ms);
}

void RobotApi::updateRange(uint32_t now_ms) {
  stereo_.update(now_ms);
}

void RobotApi::update(uint32_t now_ms) {
  now_ms_ = now_ms;
  cal_.update(now_ms);

  // ---- 感知：地标检测 ----
  pose_.update(base_.pose());
  Landmark landmark = landmark_.update(stereo_.leftRaw(), stereo_.left(), base_.targetVMmS());
  if (landmark == Landmark::ReachWall) wall_reached_ = true;
  if (landmark == Landmark::Stuck) stuck_ = true;
  // 地标事件只在变化时发送一次，避免同一个地标每个采样周期都产生一个事件
  if (landmark != Landmark::None && landmark != last_landmark_) {
    osa::eventPost(static_cast<uint8_t>(Event::Landmark), static_cast<int16_t>(landmark));
  }
  last_landmark_ = landmark;

  // ---- 对平测试：先原地转到与墙面垂直，再前进 ----
  // 串口 `align` 命令启动，只在待命状态运行。用比例控制做角度闭环：ω = kp × 相对角，
  // 随角度减小而减小，避免用滞后的角度做全量一次性修正造成左右大幅震荡。相对角为正表示
  // 右路更远（车头顺时针偏转），正 ω 表示逆时针，两者同号相消。对平阶段超时未对准则中止，不前进。
  if (debug_mode_ == DebugMode::AlignTest) {
    if (!align_drive_started_) {
      // 对平超时：没有对准，直接结束，不前进后退
      if (static_cast<int32_t>(now_ms - align_deadline_ms_) >= 0) {
        mobility_.stop();
        debug_mode_ = DebugMode::None;
        align_drive_started_ = false;
      } else if (stereo_.angleValid()) {
        int16_t angle = stereo_.angleDeg10();
        int16_t deadband = static_cast<int16_t>(cfg::get(cfg::Id::align_angle_deadband_deg10));
        if (angle > deadband || angle < -deadband) {
          int32_t kp = cfg::get(cfg::Id::align_angle_kp_1_s);
          int32_t omega = kp * angle * 1745 / 1000;
          if (omega > kAlignOmegaLimit) omega = kAlignOmegaLimit;
          if (omega < -kAlignOmegaLimit) omega = -kAlignOmegaLimit;
          mobility_.driveOpenLoop(0, static_cast<int16_t>(omega));
        } else {
          // 已对平：停转并前进
          mobility_.stop();
          align_drive_started_ = true;
          newMotion();
          mobility_.driveStraight(align_dist_mm_, align_speed_mm_s_);
        }
      } else {
        // 角度暂时无效（例如转角太大波束扫过没墙的方向）：停转，等下一周期再判断
        mobility_.stop();
      }
    } else if (mobility_.status() == MoveStatus::Done) {
      mobility_.stop();
      debug_mode_ = DebugMode::None;
      align_drive_started_ = false;
    }
  }

  // ---- 任务流程 ----
  // 轨迹段表中的 ToRange 段用「到达墙面」作为结束条件
  // 当前轨迹段不是 ToRange 段时 wallTarget() 返回 cfg::Id::Count，cfg::get 对它返回 0，
  // 也就是不检测「到达墙面」。
  landmark_.setWallTarget(static_cast<uint16_t>(cfg::get(mission_.wallTarget())));
  mission_.update(now_ms, status(), *this);
  if (mission_.state() != last_state_) {
    last_state_ = mission_.state();
    if (last_state_ == RobotState::Finished) osa::eventPost(static_cast<uint8_t>(Event::MissionDone), 0);
    landmark_.reset();  // 新的状态从干净的历史开始
  }
  if (fault_ != ErrorCode::None) return;

  // ---- 单独执行的动作序列（调试用） ----
  if (seq_active_) {
    int8_t r = seq_.update(now_ms, status(), *this, seq_source_);
    if (r < 0) {
      raiseFault(ErrorCode::StateTimeout);
      return;
    }
    if (r > 0) {
      seq_active_ = false;
      osa::eventPost(static_cast<uint8_t>(Event::SequenceDone), 0);
    }
  }

  // ---- 动作超时：行驶指令或工作臂动作没有按时完成 ----
  MoveStatus move = mobility_.status();
  if (move != move_reported_) {
    if (move == MoveStatus::Done) osa::eventPost(static_cast<uint8_t>(Event::MoveDone), 0);
    move_reported_ = move;
  }
  if (move == MoveStatus::Failed) {
    raiseFault(ErrorCode::MoveTimeout);
    return;
  }
  BucketStatus bucket = bucket_.status();
  if (bucket != bucket_reported_) {
    if (bucket == BucketStatus::Done) osa::eventPost(static_cast<uint8_t>(Event::BucketDone), 0);
    bucket_reported_ = bucket;
  }
  if (bucket == BucketStatus::Failed) {
    raiseFault(ErrorCode::BucketTimeout);
    return;
  }

  // ---- 启动：待命状态下收到启动信号，或运行模式下自检完成后自动启动 ----
  bool auto_start = auto_start_armed_;
  if ((start_signal_ || auto_start) && mission_.canStart() && !seq_active_ &&
      (mode_ == ControlMode::None || mode_ == ControlMode::Auto)) {
    auto_start_armed_ = false;  // 只触发一次
    mobility_.stop();
    mode_ = ControlMode::Auto;
    mission_.requestStart();
  }
}

void RobotApi::updateSafety(uint32_t now_ms) {
  now_ms_ = now_ms;

  // 事件队列溢出说明事件没有被及时处理
  if (osa::eventOverflow()) raiseFault(ErrorCode::EventOverflow);

  // 调试输出超时：电机直接输出归零，开环行驶立即停车
  if (debug_mode_ != DebugMode::None && debug_mode_ != DebugMode::AlignTest &&
      static_cast<int32_t>(now_ms - debug_until_ms_) >= 0) {
    if (debug_mode_ == DebugMode::MotorOutput) {
      base_.setRawOutput(0, 0);
    } else {
      mobility_.halt();
    }
    debug_mode_ = DebugMode::None;
  }

  // 防撞：行驶中前方距离小于减速距离时减速，小于紧急距离时停车
  bool forward = base_.targetVMmS() > 0;
  uint16_t scale = 1000;
  if (forward && fault_ == ErrorCode::None) {
    // 紧急停车用中值滤波后的距离：低通滤波的滞后有好几个采样周期，用来刹车太慢。
    // 减速用低通滤波后的距离，让车速平稳。
    // 紧急停车：取两路中最近的一个样本，任何一侧前方出现障碍都要处理。
    // 单个样本可能是干扰，所以连续两次都太近才停车。减速仍然使用滤波后的距离。
    RangeReading close_left = stereo_.leftLatest();
    RangeReading close_right = stereo_.rightLatest();
    RangeReading close = close_left.mm <= close_right.mm ? close_left : close_right;
    bool too_close = close.quality == RangeQuality::Good && close.mm < stopDistance(mission_.state());
    obstacle_count_ = too_close ? static_cast<uint8_t>(obstacle_count_ + 1) : 0;
    RangeReading raw_left = stereo_.leftRaw();
    RangeReading raw_right = stereo_.rightRaw();
    RangeReading raw = raw_left.mm <= raw_right.mm ? raw_left : raw_right;
    if (obstacle_count_ >= kObstacleConfirm) raiseFault(ErrorCode::Obstacle);
    RangeReading filtered = stereo_.left().mm <= stereo_.right().mm ? stereo_.left() : stereo_.right();
    if (raw.quality == RangeQuality::Good && raw.mm < stopDistance(mission_.state())) {
      raiseFault(ErrorCode::Obstacle);
    } else if (filtered.quality == RangeQuality::Good && !closeRangeState(mission_.state()) &&
               filtered.mm < static_cast<uint16_t>(cfg::get(cfg::Id::slow_distance_mm))) {
      scale = kSlowScale;
    }
  }
  // 姿态传感器失效（S-13）：在坡道上时停车并报告故障；在平地上改用编码器航向并降低车速
  if (imu_present_ && !attitude_.healthy(now_ms)) {
    if (mission_.running() && attitude_.attitude().on_ramp) {
      raiseFault(ErrorCode::ImuLost);
    } else if (scale > kImuLostScale) {
      scale = kImuLostScale;
    }
  }
  mobility_.setSpeedScale(scale);

  // 传感器异常：任务执行过程中超声波连续没有回波。
  // 原地转向时波束扫过没有墙面的方向，本来就可能没有回波，这时不做判断。
  const int16_t kTurningMradS = 50;
  bool turning = base_.omegaMradS() > kTurningMradS || base_.omegaMradS() < -kTurningMradS;
  if (mission_.running() && !turning && !stereo_.isHealthy(now_ms)) raiseFault(ErrorCode::SensorLost);

  // 看门狗：每一轮任务都执行完后喂狗。程序卡死时看门狗复位，复位后小车处于停止状态。
  if (osa::cycleComplete()) hal::watchdogFeed();
}
