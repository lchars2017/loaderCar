/**
 * @file src/app/calibration/calibration_manager.h
 * @brief 半自动标定会话：采集静止样本、运行拟合并把结果写入标定块。
 * @details
 * 控制台发出 `cal ...` 命令后，命令本身立即返回，采样在周期任务里推进：
 *   * `cal range point <卷尺mm> <角度0.1°>` 开始 2 s 采样，结束时把中值加入样本表；
 *   * `cal range solve` 用已采集的样本反演安装几何；
 *   * `cal imu level` 开始 2 s 静止采样，结束时求水平零位和陀螺零偏。
 *
 * 采样期间 `active()` 为 true，任务启动会被拒绝；调用方应在停车/急停/故障时
 * 调用 `abort()`。所有结果先写 RAM 标定块，`cal save` 才落盘。
 */
#pragma once

#include <stdint.h>

#include "control/bucket/bucket_controller.h"
#include "control/calibration/arm_calib.h"
#include "control/calibration/imu_calib.h"
#include "control/calibration/range_calib.h"
#include "control/detection/stereo_range.h"
#include "control/perception/attitude.h"

/** @brief 当前正在进行的标定会话。 */
enum class CalSession : uint8_t {
  None = 0,  ///< 空闲
  Range,     ///< 超声安装几何
  Imu,       ///< IMU 水平零位/陀螺零偏
};

/** @brief 半自动标定会话管理。 */
class CalibrationManager {
 public:
  /**
   * @brief 构造标定管理。
   * @param[in] stereo 两路超声波。
   * @param[in] attitude 姿态估计器。
   * @param[in] bucket 工作臂控制。
   */
  CalibrationManager(StereoRange& stereo, AttitudeEstimator& attitude, BucketController& bucket)
      : stereo_(stereo), attitude_(attitude), bucket_(bucket) {}

  /**
   * @brief 初始化会话状态。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void begin(uint32_t now_ms);

  /**
   * @brief 周期推进采样和拟合。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void update(uint32_t now_ms);

  /**
   * @brief 开始一轮超声标定，清空之前的样本。
   * @return 当前没有会话时返回 true。
   */
  bool rangeStart();

  /**
   * @brief 开始采集一个超声样本点。
   * @param[in] tape_mm 卷尺测得的车体中心到墙面距离，mm。
   * @param[in] angle_deg10 车头相对墙面法线的夹角，0.1°。
   * @return 会话正确且当前没有在采样时返回 true。
   */
  bool rangePoint(int16_t tape_mm, int16_t angle_deg10);

  /**
   * @brief 用已采集的样本反演超声安装几何并写入标定块。
   * @return 拟合成功并写入时返回 true。
   */
  bool rangeSolve();

  /**
   * @brief 开始一轮 IMU 水平零位采样。
   * @return 当前没有会话时返回 true。
   */
  bool imuLevel();

  /**
   * @brief 记录一个关节的脉宽—角度标记点。
   * @param[in] joint 关节编号 0～3。
   * @param[in] angle_deg10 角度尺测得的物理角，0.1°。
   * @return 关节有效且标记点未满时返回 true。
   */
  bool armMark(uint8_t joint, int16_t angle_deg10);

  /**
   * @brief 用已记录的标记点拟合一个关节，并写入标定块。
   * @param[in] joint 关节编号 0～3。
   * @return 拟合成功并写入时返回 true。
   */
  bool armSolve(uint8_t joint);

  /**
   * @brief 记录一个预设姿态中的一个关节当前角度。
   * @param[in] pose 预设姿态编号。
   * @param[in] joint 关节编号 0～3。
   * @return 姿态和关节有效时返回 true。
   */
  bool poseMark(PoseId pose, uint8_t joint);

  /**
   * @brief 四个关节都记录后，把预设姿态写入标定块。
   * @param[in] pose 预设姿态编号。
   * @return 四个关节都已记录且写入成功时返回 true。
   */
  bool poseSave(PoseId pose);

  /**
   * @brief 把当前四个关节角度记录为铲斗落地姿态（ScoopDown）。
   * @return 写入成功时返回 true。
   */
  bool armGround();

  /**
   * @brief 设置铲取前进距离。
   * @param[in] mm 距离，mm。
   * @return 数值在标定范围内时返回 true。
   */
  bool scoopSet(int16_t mm);

  /**
   * @brief 中止当前会话，不写入任何结果。
   */
  void abort();

  /** @brief 是否有会话正在进行。 */
  bool active() const { return session_ != CalSession::None; }

  /** @brief 当前会话类型。 */
  CalSession session() const { return session_; }

  /** @brief 是否正在采集样本。 */
  bool sampling() const { return sampling_; }

  /** @brief 超声已采集的样本点数。 */
  uint8_t rangePoints() const { return point_count_; }

  /**
   * @brief 当前采样进度。
   * @return 0～100。
   */
  uint8_t progress() const;

 private:
  static const uint8_t kMaxRangePoints = 12;   ///< 超声样本点上限
  static const uint8_t kMaxRangeSamples = 16;  ///< 每个点每路的原始样本上限
  static const uint8_t kMaxImuSamples = 32;    ///< IMU 样本上限

  /**
   * @brief 结束当前超声采样点，把中值加入样本表。
   */
  void finishRangePoint();

  /**
   * @brief 结束 IMU 采样，求零位并写入标定块。
   */
  void finishImuLevel();

  /**
   * @brief 求一组无符号数的中值。
   * @param[in] values 样本数组，调用后顺序会被打乱。
   * @param[in] count 样本个数。
   * @return 中值；没有样本时返回 0。
   */
  static uint16_t median(uint16_t* values, uint8_t count);

  StereoRange& stereo_;
  AttitudeEstimator& attitude_;
  BucketController& bucket_;

  CalSession session_ = CalSession::None;
  bool sampling_ = false;
  uint32_t now_ms_ = 0;
  uint32_t sample_until_ms_ = 0;
  uint32_t last_sample_ms_ = 0;

  // 超声采样
  RangeCalPoint points_[kMaxRangePoints];
  uint8_t point_count_ = 0;
  int16_t pending_tape_mm_ = 0;
  int16_t pending_angle_deg10_ = 0;
  uint16_t left_samples_[kMaxRangeSamples];
  uint16_t right_samples_[kMaxRangeSamples];
  uint8_t left_count_ = 0;
  uint8_t right_count_ = 0;
  uint32_t last_left_t_ms_ = 0;
  uint32_t last_right_t_ms_ = 0;

  // IMU 采样
  ImuLevelSample imu_samples_[kMaxImuSamples];
  uint8_t imu_count_ = 0;
  uint32_t last_imu_t_us_ = 0;
  uint32_t last_imu_sample_ms_ = 0;

  // 工作臂：每个关节最多记录 4 个脉宽—角度标记点
  static const uint8_t kMaxArmMarks = 4;
  ArmJointPoint arm_marks_[4][kMaxArmMarks];
  uint8_t arm_mark_count_[4] = {0, 0, 0, 0};
  int16_t pose_mark_[static_cast<uint8_t>(PoseId::Count)][4];
  uint8_t pose_mark_mask_[static_cast<uint8_t>(PoseId::Count)] = {0};
};