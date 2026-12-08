/**
 * @file src/app/mission/mission_sm.h
 * @brief 任务状态机，以及它使用的轨迹段执行器和动作序列执行器。
 * @details
 * 状态流程：
 *
 *   INIT → SELF_CHECK → STANDBY → GO_TO_B → ALIGN_B → SCOOP
 *        → GO_TO_C → ALIGN_C → DUMP → RETURN → FINISHED
 *        （SCOOP～DUMP 可以循环多次，直到各批岩石都处理完）
 *   任一运行状态发生故障或超时 → FAULT，只有复位才能退出
 *
 * 状态机不直接操作设备。它通过 CommandSink（调度接口）发出指令，
 * 所以互锁、指令源仲裁和安全检查对它同样有效。
 */
#pragma once

#include <stdint.h>

#include "app/robot_types.h"
#include "config/mission_table.h"
#include "control/perception/perception.h"

// ---------------------------------------------------------------------------
// 轨迹段执行器：按轨迹段表逐段发出行驶指令。
// ---------------------------------------------------------------------------
/** @brief 轨迹段执行器。 */
class TrajectoryRunner {
 public:
  /**
   * @brief 开始执行一张轨迹段表。
   * @param[in] segs 轨迹段表。
   * @param[in] count 段数。
   */
  void start(const cfg::TrajSeg* segs, uint8_t count);

  /**
   * @brief 取消执行。
   */
  void cancel();

  /**
   * @brief 判断是否正在执行。
   * @return 正在执行时返回 true。
   */
  bool running() const { return running_; }

  /**
   * @brief 读取当前段的「到达墙面」目标距离配置项。
   * @return 当前段是 ToRange 段时返回它的目标距离配置项，否则返回 cfg::Id::Count。
   * @note 调度接口据此设置地标检测的「到达墙面」目标。
   */
  cfg::Id wallTarget() const;

  /**
   * @brief 推进轨迹执行。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @param[in] st 整车状态。
   * @param[in] sink 指令出口。
   * @param[in] source 指令源。
   * @return 0 表示进行中，1 表示全部完成，-1 表示失败。
   */
  int8_t update(uint32_t now_ms, const RobotStatus& st, CommandSink& sink, CmdSource source);

 private:
  const cfg::TrajSeg* segs_ = 0;
  uint8_t count_ = 0;
  uint8_t index_ = 0;
  bool running_ = false;
  bool issued_ = false; ///< 当前这一段的指令已经发出
};

// ---------------------------------------------------------------------------
// 动作序列执行器：逐步执行「步骤表」。
// 每一步是一个行驶指令或工作臂动作，完成条件是行驶完成、工作臂到位或顶住障碍。
// ---------------------------------------------------------------------------
/** @brief 动作序列执行器。 */
class Sequencer {
 public:
  /**
   * @brief 开始执行一个动作序列。
   * @param[in] seq_id 序列编号：0 铲取，1 卸货。
   * @return 编号不合法时返回 false。
   */
  bool start(uint8_t seq_id);

  /**
   * @brief 取消执行。
   */
  void cancel();

  /**
   * @brief 判断是否正在执行。
   * @return 正在执行时返回 true。
   */
  bool running() const { return steps_ != 0; }

  /**
   * @brief 推进动作序列。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @param[in] st 整车状态。
   * @param[in] sink 指令出口。
   * @param[in] source 指令源。
   * @return 0 表示进行中，1 表示完成，-1 表示某一步失败或超时。
   */
  int8_t update(uint32_t now_ms, const RobotStatus& st, CommandSink& sink, CmdSource source);

 private:
  const cfg::SeqStep* steps_ = 0;
  uint8_t count_ = 0;
  uint8_t index_ = 0;
  bool issued_ = false; ///< 当前这一步的指令已经发出
  bool armed_ = false;  ///< 等待确定这一步的起始时刻
  uint32_t step_start_ms_ = 0;
};

// ---------------------------------------------------------------------------
// 任务状态机
// ---------------------------------------------------------------------------
/** @brief 周期计算的上下文。 */
struct MissionCtx {
  uint32_t now_ms;          ///< 当前时刻，单位 ms
  const RobotStatus& st;    ///< 整车状态
  CommandSink& sink;        ///< 指令出口
  RobotState next;          ///< onTick 把它设为其他值来切换状态
};

class MissionStateMachine;

/** @brief 状态表中的一行：状态、超时配置以及进入动作和周期动作。 */
struct MissionRow {
  RobotState state;
  cfg::Id timeout; ///< 超时配置项；cfg::Id::Count 表示没有超时
  /** @brief 进入状态时执行的动作；没有时为空指针。 @param[in,out] ctx 周期上下文。 */
  void (MissionStateMachine::*onEnter)(MissionCtx& ctx);
  /** @brief 每个周期执行的动作；结束状态没有时为空指针。 @param[in,out] ctx 周期上下文。 */
  void (MissionStateMachine::*onTick)(MissionCtx& ctx);
};

/** @brief 任务状态机。 */
class MissionStateMachine {
 public:
  /**
   * @brief 构造任务状态机。
   * @param[in] align 距离和相对角对位控制器。
   */
  MissionStateMachine(StereoAlignController& align) : align_(align) {}

  /**
   * @brief 进入 INIT 状态。
   */
  void begin();

  /**
   * @brief 推进状态机。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @param[in] st 整车状态。
   * @param[in] sink 指令出口。
   */
  void update(uint32_t now_ms, const RobotStatus& st, CommandSink& sink);

  /**
   * @brief 请求启动任务。
   * @note 只在待命状态下有效，下一次 update() 时开始执行。
   */
  void requestStart();

  /**
   * @brief 中止任务，回到待命状态。
   */
  void abort();

  /**
   * @brief 报故障，转到 FAULT 状态。
   */
  void forceFault();

  /**
   * @brief 复位故障：FAULT → SELF_CHECK。
   */
  void reset();

  /**
   * @brief 读取当前状态。
   * @return 当前状态。
   */
  RobotState state() const { return state_; }

  /**
   * @brief 读取在当前状态中停留的时间。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @return 停留时间，单位 ms。
   */
  uint32_t stateAgeMs(uint32_t now_ms) const { return now_ms - since_ms_; }

  /**
   * @brief 判断是否处于任务流程的运行状态。
   * @return 待命之后、结束之前返回 true。
   */
  bool running() const;

  /**
   * @brief 判断当前是否可以启动任务。
   * @return 处于待命状态时返回 true。
   */
  bool canStart() const { return state_ == RobotState::Standby; }

  /**
   * @brief 读取当前轨迹段的「到达墙面」目标距离配置项。
   * @return 当前段是 ToRange 段时返回它的配置项，否则返回 cfg::Id::Count。
   */
  cfg::Id wallTarget() const { return traj_.wallTarget(); }

  /**
   * @brief 读取状态的名称。
   * @param[in] state 任务状态。
   * @return 静态字符串，例如 "STANDBY"。
   */
  static const char* name(RobotState state);

  /**
   * @brief 查询状态表中的一行。
   * @param[in] state 任务状态。
   * @return 对应的行；没有时返回空指针。
   */
  static const MissionRow* row(RobotState state);

  /**
   * @brief 读取状态表。
   * @return 状态表首地址。
   */
  static const MissionRow* table();

  /**
   * @brief 读取已经投放的批次数。
   * @return 已完成的「收集 → 投放」往返次数。
   */
  uint8_t batchesDone() const { return batches_done_; }

  /**
   * @brief 读取计划的批次数。
   * @return 配置表中的批次数。
   */
  uint8_t batchesPlanned() const { return static_cast<uint8_t>(cfg::get(cfg::Id::mission_batches)); }

  /**
   * @brief 读取任务开始以来经过的时间。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @return 经过的时间，单位 ms；任务还没有开始时返回 0。
   */
  uint32_t missionElapsedMs(uint32_t now_ms) const {
    return mission_started_ ? now_ms - mission_start_ms_ : 0;
  }

 private:
  friend struct MissionRow; ///< 状态表中引用了下面这些私有成员函数

  // 各状态的进入动作和周期动作
  /** @brief INIT 状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterInit(MissionCtx&) {}
  /** @brief INIT 状态的周期动作。 @param[in,out] ctx 周期上下文。 */
  void tickInit(MissionCtx& ctx);
  /** @brief SELF_CHECK 状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterSelfCheck(MissionCtx& ctx);
  /** @brief SELF_CHECK 状态的周期动作。 @param[in,out] ctx 周期上下文。 */
  void tickSelfCheck(MissionCtx& ctx);
  /** @brief STANDBY 状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterStandby(MissionCtx& ctx);
  /** @brief STANDBY 状态的周期动作。 @param[in,out] ctx 周期上下文。 */
  void tickStandby(MissionCtx& ctx);
  /** @brief 轨迹行驶状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterTrajectory(MissionCtx& ctx);
  /** @brief 轨迹行驶状态的周期动作。 @param[in,out] ctx 周期上下文。 */
  void tickTrajectory(MissionCtx& ctx);
  /** @brief 距离对位状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterAlign(MissionCtx& ctx);
  /** @brief 距离对位状态的周期动作。 @param[in,out] ctx 周期上下文。 */
  void tickAlign(MissionCtx& ctx);
  /** @brief 动作序列状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterSequence(MissionCtx& ctx);
  /** @brief 动作序列状态的周期动作。 @param[in,out] ctx 周期上下文。 */
  void tickSequence(MissionCtx& ctx);
  /** @brief FINISHED 状态的进入动作。 @param[in,out] ctx 周期上下文。 */
  void enterFinished(MissionCtx& ctx);

  /**
   * @brief 切换到新的状态。
   * @param[in] next 下一个状态。
   * @note 进入动作在下一次 update() 时执行。
   */
  void transition(RobotState next);

  /**
   * @brief 判断投放完一批之后是否还要再收集一批。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @return 还有未完成的批次，并且时间预算允许时返回 true。
   */
  bool anotherBatch(uint32_t now_ms) const;

  StereoAlignController& align_;
  RobotState state_ = RobotState::Init;
  uint32_t since_ms_ = 0;
  bool need_enter_ = false;        ///< 已经切换到新的状态，等待执行进入动作
  bool start_requested_ = false;
  uint32_t selfcheck_raw_ms_ = 0;  ///< 进入自检时，最后一个中值样本的采样时刻
  uint8_t settle_count_ = 0;       ///< 距离对位：在死区内保持的周期数
  bool align_stopped_ = false;

  uint32_t mission_start_ms_ = 0; ///< 任务开始的时刻
  bool mission_started_ = false;
  uint8_t batches_done_ = 0;      ///< 已经投放的批次数

  TrajectoryRunner traj_;
  Sequencer seq_;
};