/**
 * @file src/app/robot_types.h
 * @brief 调度接口层的数据类型：指令、状态、事件、错误码。
 * @details
 * 任何指令源都把外部输入翻译成 Command，再交给 RobotApi。
 */
#pragma once

#include <stdint.h>

#include "control/bucket/bucket_controller.h"
#include "control/detection/range_probe.h"
#include "control/mobility/mobility.h"

// ---------------------------------------------------------------------------
// 故障码
// ---------------------------------------------------------------------------
/** @brief 故障码。 */
enum class ErrorCode : uint8_t {
  None = 0,
  StateTimeout,   ///< 当前状态的持续时间超过设定值
  MoveTimeout,    ///< 行驶指令超时没有完成
  BucketTimeout,  ///< 工作臂动作超时没有完成
  SensorLost,     ///< 超声波连续没有回波
  Obstacle,       ///< 前方距离小于紧急停车距离
  EventOverflow,  ///< 事件队列溢出
  SelfCheck,      ///< 自检没有通过
  MissionTimeLimit, ///< 任务的总时间超过了硬限（比赛限时 120 s）
  ImuLost,        ///< 姿态传感器（MPU6050）失效，而小车正在坡道上
};

// ---------------------------------------------------------------------------
// 指令
// ---------------------------------------------------------------------------
/** @brief 指令源。同一时刻只有一个指令源拥有控制权。 */
enum class CmdSource : uint8_t { Mission = 0, Console, External };

/** @brief 标定块的操作类型。arg 的含义见各枚举值的说明。 */
enum class CalOp : uint8_t {
  Set,         ///< arg[1] 标定项编号，arg[2] 数值
  Save,        ///< 保存标定块
  Reset,       ///< arg[1] 要清除的类别掩码
  RangeStart,  ///< 开始一轮超声标定
  RangePoint,  ///< arg[1] 卷尺距离 mm，arg[2] 相对角 0.1°
  RangeSolve,  ///< 用已采集的样本反演超声几何
  ImuLevel,    ///< 采集水平静止样本
  ArmMark,     ///< arg[1] 关节 0..3，arg[2] 物理角 0.1°
  ArmSolve,    ///< arg[1] 关节 0..3
  PoseMark,    ///< arg[1] 姿态编号，arg[2] 关节 0..3
  PoseSave,    ///< arg[1] 姿态编号
  ArmGround,   ///< 把当前姿态记录为 ScoopDown
  ScoopSet,    ///< arg[1] 铲取前进距离 mm
  Abort,       ///< 中止当前采样会话
};

/** @brief 指令类型。arg 的含义见各枚举值的说明。 */
enum class CmdType : uint8_t {
  StartMission,     ///< 启动任务
  StopMotion,       ///< 减速停车
  Halt,             ///< 急停：立即停止输出
  ResetFault,       ///< 复位故障
  DriveStraight,    ///< arg[0] 距离 mm（负数表示后退），arg[1] 速度 mm/s
  TurnInPlace,      ///< arg[0] 角度 0.1°（正数左转），arg[1] 角速度 °/s
  DriveArc,         ///< arg[0] 角度 0.1°，arg[1] 半径 mm，arg[2] 速度 mm/s
  DriveOpenLoop,    ///< arg[0] 车速 mm/s，arg[1] 角速度 mrad/s
  BucketMoveTo,     ///< arg[0] 预设姿态编号，arg[1] 时限 ms（0 表示用默认值）
  BucketMoveCustom, ///< arg[0..3] 四个关节的角度 0.1°，kArgKeep 表示保持当前角度
  BucketHold,       ///< 工作臂保持当前角度
  RunSequence,      ///< 单独执行动作序列：arg[0] 为 SequenceId
  SetParam,         ///< arg[0] 配置项编号，arg[1] 数值
  SaveParams,       ///< 保存配置
  SetMotorOutput,   ///< 手动调试：arg[0]、arg[1] 左右电机的输出（千分比），arg[2] 超时 ms（0 表示默认）
  SetWheelOutput,   ///< 手动调试：arg[0] 轮子编号 0..3（0 右后、1 右前、2 左前、3 左后），arg[1] 输出（千分比），arg[2] 超时 ms（0 表示默认）
  CalibrateImu,     ///< 重新校准陀螺仪零偏：小车必须静止
  SetServoPulse,    ///< 调试：arg[0] 关节 0..3，arg[1] 脉宽 µs，arg[2] 超时 ms（0 表示默认）
  ResetParams,      ///< 全部参数恢复默认值：只改 RAM，不写 EEPROM
  Calibrate,        ///< 标定块操作：arg[0] 为 CalOp，后续参数由操作类型决定
  AlignTest,        ///< 对平测试：先原地转到与墙面垂直，再前进 arg[0] mm（速度 arg[1] mm/s）
};

/** @brief 在 BucketMoveCustom 中表示保持该关节的当前角度。 */
const int32_t kArgKeep = INT32_MIN;

/** @brief 一条指令。 */
struct Command {
  CmdType type;      ///< 指令类型
  CmdSource source;  ///< 指令源
  int32_t arg[4];    ///< 参数，含义由指令类型决定
};

/** @brief 动作序列编号。 */
enum class SequenceId : uint8_t { Scoop = 0, Dump = 1 };

/** @brief 指令被拒绝的原因。 */
enum class RejectReason : uint8_t {
  None = 0,
  Busy,             ///< 上一个动作还没有结束
  FaultActive,      ///< 有故障没有复位
  NotOwner,         ///< 另一个指令源拥有控制权
  ExternalDisabled, ///< 配置表不允许外部控制
  InterlockArm,     ///< 工作臂不在行驶姿态，不能高速行驶
  InterlockSpeed,   ///< 小车正在行驶，不能转动工作臂
  BadArgument,      ///< 参数不合法
  BadState,         ///< 当前状态下不接受这个指令
  SequenceActive,   ///< 动作序列正在执行
};

/** @brief 指令的执行结果。 */
struct CommandResult {
  bool accepted;       ///< 指令是否被接受
  RejectReason reason; ///< 被拒绝的原因；accepted 为 true 时为 RejectReason::None
};

/** @brief 指令源的统一出口，所有指令源都通过它控制小车。 */
class CommandSink {
 public:
  /**
   * @brief 发出指令。
   * @param[in] cmd 指令。
   * @param[out] result 执行结果，被拒绝时给出原因。
   * @return 指令被接受时返回 true。
   */
  virtual bool command(const Command& cmd, CommandResult& result) = 0;

  /**
   * @brief 报告故障。
   * @param[in] err 故障码。
   */
  virtual void raiseFault(ErrorCode err) = 0;
};

// ---------------------------------------------------------------------------
// 状态
// ---------------------------------------------------------------------------
/** @brief 任务状态机的状态。 */
enum class RobotState : uint8_t {
  Init,      ///< 初始化 HAL 和各模块，加载配置，工作臂回初始位
  SelfCheck, ///< 检查传感器
  Standby,   ///< 待命，等待启动信号
  GoToB,     ///< 行驶到取货点
  AlignB,    ///< 取货位对位
  Scoop,     ///< 铲取
  GoToC,     ///< 载货行驶到卸货点
  AlignC,    ///< 卸货位对位
  Dump,      ///< 向 Hopper 投放岩石
  Return,    ///< 返回 System End Zone
  Finished,  ///< 任务结束
  Fault      ///< 故障停机，只有复位才能退出
};

/** @brief 当前的控制模式。 */
enum class ControlMode : uint8_t { None = 0, Auto, Manual, External };

/** @brief 对外报告的整车状态快照。 */
struct RobotStatus {
  ControlMode mode;
  RobotState state;
  ErrorCode fault;         ///< 当前故障，None 表示没有故障
  RobotState fault_state;  ///< 故障发生时所处的状态
  uint32_t state_age_ms;   ///< 在当前状态中停留的时间

  int16_t v_mm_s;          ///< 当前规划的车速
  int16_t omega_mrad_s;
  int16_t target_v_mm_s;   ///< 指令车速
  Pose pose;               ///< 推算的位姿

  RangeReading range;      ///< 左路低通滤波后的距离
  RangeReading range_raw;  ///< 左路中值滤波后的距离
  hal::RangeSample range_sample;       ///< 左路最近一次原始回波样本
  bool range_sample_valid;             ///< 左路是否收到过原始样本
  uint8_t range_no_echo_count;         ///< 左路连续无回波次数
  uint32_t range_samples;              ///< 左路已处理样本总数
  hal::RangeSample range_sample_right; ///< 右路最近一次原始回波样本
  bool range_sample_right_valid;       ///< 右路是否收到过原始样本
  uint8_t range_no_echo_right;         ///< 右路连续无回波次数
  uint32_t range_samples_right;        ///< 右路已处理样本总数
  bool sensor_healthy;     ///< 两路超声波都没有连续无回波
  RangeReading range_right;  ///< 右路低通滤波后的距离（range 是左路的）
  uint16_t range_mean_mm;    ///< 两路的平均距离，mm
  bool range_mean_valid;     ///< 至少有一路距离有效
  int16_t angle_deg10;       ///< 两路超声波测得的相对角，0.1°
  bool angle_valid;          ///< 相对角可以使用
  int16_t pitch_deg10;       ///< 坡道俯仰角，0.1°
  int16_t roll_deg10;        ///< 横滚角，0.1°
  bool imu_healthy;          ///< 姿态传感器工作正常
  bool heading_from_imu;     ///< 航向角当前来自陀螺仪（否则来自编码器）
  bool on_ramp;              ///< 认为正在坡道上
  uint16_t calib_mask;       ///< 已标定类别掩码，见 cal::Category
  bool calib_dirty;          ///< 标定块有未保存的修改
  uint8_t calib_session;     ///< 当前标定会话，见 CalSession
  uint8_t calib_points;      ///< 超声标定已采集的样本点数
  uint8_t calib_progress;    ///< 当前采样进度，0～100
  int16_t arm_tip_x_mm;      ///< 铲斗尖端标称前伸量，mm
  int16_t arm_tip_z_mm;      ///< 铲斗尖端标称离地高度，mm

  MoveStatus move;
  BucketStatus bucket;
  BucketPose joints;       ///< 四个关节的指令角度（0.1°）

  bool start_signal;       ///< 启动信号的当前电平

  // 下面两个标志针对当前这条行驶指令，发出新的行驶指令时清除
  bool wall_reached;       ///< 测距达到了「到达墙面」的目标距离
  bool stuck;              ///< 车体顶住了障碍
  uint8_t batches_done;    ///< 已经投放的批次数
  uint8_t batches_planned; ///< 计划的批次（收集 → 投放往返）数
  uint32_t mission_elapsed_ms; ///< 任务开始以来经过的时间
};

// ---------------------------------------------------------------------------
// 事件。事件码直接放入 OS 适配层的事件队列。
// ---------------------------------------------------------------------------
/** @brief 上报给上层的事件码。 */
enum class Event : uint8_t {
  None = 0,
  StateEntered,  ///< arg：进入的状态（RobotState）
  FaultRaised,   ///< arg：故障码
  FaultCleared,
  MissionDone,
  MoveDone,
  MoveFailed,
  BucketDone,
  BucketFailed,
  Landmark,      ///< arg：地标（Landmark）
  SequenceDone,  ///< arg：序列编号
  ParamsSaved,
};