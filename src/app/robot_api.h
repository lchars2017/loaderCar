/**
 * @file src/app/robot_api.h
 * @brief 调度接口层对外提供的唯一接口。
 * @details
 * 所有指令源（自动任务流程、串口调试、外部控制器）都调用同一个 command()。
 * 互锁、指令源仲裁和安全检查只在这里实现一次，以后的指令源自动获得相同的保护。
 */
#pragma once

#include <stdint.h>

#include "app/mission/mission_sm.h"
#include "app/robot_types.h"
#include "control/bucket/bucket_controller.h"
#include "control/detection/stereo_range.h"
#include "control/perception/attitude.h"
#include "control/detection/range_probe.h"
#include "control/mobility/drive_base.h"
#include "control/mobility/mobility.h"
#include "control/perception/perception.h"

/** @brief 调度接口：指令仲裁、互锁、安全检查、故障处理和状态汇总。 */
class RobotApi : public CommandSink {
 public:
  /**
   * @brief 构造调度接口。
   * @param[in] mobility 移动控制。
   * @param[in] base 差速底盘。
   * @param[in] stereo 两路超声波的配对。
   * @param[in] landmark 地标检测器。
   * @param[in] pose 位姿推算。
   * @param[in] align 距离和相对角对位控制器。
   * @param[in] attitude 姿态估计器。
   * @param[in] bucket 工作臂控制。
   */
  RobotApi(Mobility& mobility, DriveBase& base, StereoRange& stereo, LandmarkDetector& landmark,
           PoseEstimator& pose, StereoAlignController& align, AttitudeEstimator& attitude,
           BucketController& bucket)
      : mobility_(mobility),
        base_(base),
        stereo_(stereo),
        attitude_(attitude),
        landmark_(landmark),
        pose_(pose),
        bucket_(bucket),
        mission_(align) {}

  /**
   * @brief 上电后调用一次：进入 INIT 状态。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void begin(uint32_t now_ms);

  /**
   * @brief 周期任务：推进底盘控制。
   * @param[in] now_us 当前时刻，单位 µs。
   */
  void updateMotion(uint32_t now_us);

  /**
   * @brief 周期任务：推进工作臂控制。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void updateBucket(uint32_t now_ms);

  /**
   * @brief 周期任务：推进测距。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void updateRange(uint32_t now_ms);

  /**
   * @brief 周期任务：感知与任务流程。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void update(uint32_t now_ms);

  /**
   * @brief 周期任务：安全监控，判断故障条件并喂看门狗。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void updateSafety(uint32_t now_ms);

  /**
   * @brief 执行一条指令。
   * @param[in] cmd 指令。
   * @param[out] result 执行结果；被拒绝时 result.reason 说明原因。
   * @return 指令被接受时返回 true。
   */
  bool command(const Command& cmd, CommandResult& result) override;

  /**
   * @brief 报告故障。
   * @param[in] err 故障码。
   * @note 任何模块发现故障时调用。故障状态下电机停止、舵机保持当前角度。
   */
  void raiseFault(ErrorCode err) override;

  /**
   * @brief 读取整车状态快照。
   * @return 当前状态。
   */
  RobotStatus status() const;

  /**
   * @brief 取走一个事件。
   * @param[out] e 读出的事件。
   * @param[out] arg 读出的事件参数。
   * @return 没有事件时返回 false。
   */
  bool getEvent(Event& e, int16_t& arg);

  /**
   * @brief 设置启动信号的当前电平。
   * @param[in] on true 表示启动信号有效。
   * @note 待命状态下读取。
   */
  void setStartSignal(bool on) { start_signal_ = on; }
  /**
   * @brief 告诉调度接口整车上是否装有姿态传感器。
   * @param[in] present 装有时为 true。没有装时不做传感器失效的降级和故障处理。
   */
  void setImuPresent(bool present) { imu_present_ = present; }
  /**
   * @brief 重新校准陀螺仪零偏。
   * @return 校准成功时返回 true。
   * @warning 校准时小车必须静止。
   */
  bool calibrateImu() { return attitude_.calibrate(); }

  /**
   * @brief 判断是否正在单独执行一个动作序列。
   * @return 正在执行时返回 true。
   */
  bool sequenceActive() const { return seq_active_; }

 private:
  /**
   * @brief 指令源仲裁。
   * @param[in] cmd 指令。
   * @param[out] result 被拒绝时写入原因。
   * @return 指令源拥有控制权时返回 true。
   */
  bool authorize(const Command& cmd, CommandResult& result);

  /**
   * @brief 检查互锁和参数并执行指令。
   * @param[in] cmd 指令。
   * @param[out] result 被拒绝时写入原因。
   * @return 指令被接受时返回 true。
   */
  bool dispatch(const Command& cmd, CommandResult& result);

  /**
   * @brief 清除针对上一条行驶指令的地标标志。
   * @note 发出新的行驶指令之前调用。
   */
  void newMotion();

  Mobility& mobility_;
  DriveBase& base_;
  StereoRange& stereo_;         ///< 两路超声波的配对
  AttitudeEstimator& attitude_;  ///< 姿态估计器
  bool imu_present_ = false;     ///< 整车上是否装有姿态传感器
  uint8_t obstacle_count_ = 0;   ///< 连续发现前方太近的次数
  LandmarkDetector& landmark_;
  PoseEstimator& pose_;
  BucketController& bucket_;
  MissionStateMachine mission_;
  Sequencer seq_;

  ControlMode mode_ = ControlMode::None;
  ErrorCode fault_ = ErrorCode::None;
  RobotState fault_state_ = RobotState::Init;
  RobotState last_state_ = RobotState::Init;

  bool start_signal_ = false;
  bool wall_reached_ = false;
  bool stuck_ = false;
  Landmark last_landmark_ = Landmark::None;  ///< 上一个采样周期的地标，用来只在变化时发送事件

  bool seq_active_ = false;          ///< 正在通过 RunSequence 指令执行动作序列
  CmdSource seq_source_ = CmdSource::Console;

  bool manual_active_ = false;       ///< 电机处于手动直接输出状态
  uint32_t manual_until_ms_ = 0;     ///< 手动输出的截止时刻，超时后自动停车

  uint32_t now_ms_ = 0;
  MoveStatus move_reported_ = MoveStatus::Idle;
  BucketStatus bucket_reported_ = BucketStatus::Idle;
};