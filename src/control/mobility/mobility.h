/**
 * @file src/control/mobility/mobility.h
 * @brief 移动接口：把行驶指令换算成左右电机的输出，管理轨迹段和速度规划。
 * @details
 * 所有指令都不阻塞，立即返回。行驶完成后由上层通过 isIdle() 判断。
 * 每一段行驶都用梯形速度曲线：加速度和减速度有限制，开始减速的位置由
 * 「剩余距离 = v² / (2a)」决定。
 */
#pragma once

#include <stdint.h>

#include "control/mobility/drive_base.h"

/** @brief 行驶指令的执行状态。 */
enum class MoveStatus : uint8_t { Idle, Running, Done, Failed };

/** @brief 移动控制：轨迹段执行和速度规划。 */
class Mobility {
 public:
  /**
   * @brief 构造移动控制。
   * @param[in] base 差速底盘。
   */
  explicit Mobility(DriveBase& base) : base_(base) {}

  /**
   * @brief 行驶一段直线距离。
   * @param[in] dist_mm 距离，单位 mm，负数表示后退。
   * @param[in] speed_mm_s 车速，单位 mm/s。
   * @return 指令被接受时返回 MoveStatus::Running；正在执行其他指令时返回当前状态；
   *         参数不合法时返回 MoveStatus::Failed。
   */
  MoveStatus driveStraight(int32_t dist_mm, uint16_t speed_mm_s);

  /**
   * @brief 原地转向。
   * @param[in] angle_deg10 角度，单位 0.1°，正数表示逆时针（左转）。
   * @param[in] rate_deg_s 角速度，单位 °/s。
   * @return 指令被接受时返回 MoveStatus::Running；正在执行其他指令时返回当前状态；
   *         参数不合法时返回 MoveStatus::Failed。
   */
  MoveStatus turnInPlace(int16_t angle_deg10, uint16_t rate_deg_s);

  /**
   * @brief 弧线行驶。
   * @param[in] angle_deg10 转过的角度，单位 0.1°，正数表示逆时针。
   * @param[in] radius_mm 半径，单位 mm，必须不小于 10。
   * @param[in] speed_mm_s 车速，单位 mm/s。
   * @return 指令被接受时返回 MoveStatus::Running；正在执行其他指令时返回当前状态；
   *         参数不合法时返回 MoveStatus::Failed。
   */
  MoveStatus driveArc(int16_t angle_deg10, int32_t radius_mm, uint16_t speed_mm_s);

  /**
   * @brief 持续行驶，直到调用 stop()。
   * @param[in] v_mm_s 车速，单位 mm/s，前进为正。
   * @param[in] omega_mrad_s 角速度，单位 mrad/s。
   */
  void driveOpenLoop(int16_t v_mm_s, int16_t omega_mrad_s);

  /**
   * @brief 停止当前的行驶指令，按减速度减速停车。
   */
  void stop();

  /**
   * @brief 立即停止输出。
   * @note 故障时使用。
   */
  void halt();

  /**
   * @brief 推进一个控制周期。
   * @param[in] now_us 当前时刻，单位 µs。
   */
  void update(uint32_t now_us);

  /**
   * @brief 判断是否空闲。
   * @return 没有正在执行的行驶指令时返回 true。
   */
  bool isIdle() const { return status_ == MoveStatus::Idle; }

  /**
   * @brief 读取行驶状态。
   * @return 当前状态。
   */
  MoveStatus status() const { return status_; }

  /**
   * @brief 限制车速。
   * @param[in] per_mille 上限，单位千分比，1000 表示不限制。
   * @note 防撞减速和距离对位使用。
   */
  void setSpeedScale(uint16_t per_mille) { base_.setSpeedScale(per_mille); }

 private:
  /** @brief 当前正在执行的行驶指令的种类。 */
  enum class Kind : uint8_t { None, Straight, Turn, Arc, ArcFixHeading, OpenLoop };
  /** @brief 行驶指令进行到哪个阶段：行驶中，或者已经到位、正在减速停车。 */
  enum class Phase : uint8_t { Moving, Stopping };

  /**
   * @brief 记录新指令的类型并进入运行状态。
   * @param[in] kind 指令类型。
   */
  void start(Kind kind);

  /**
   * @brief 立即停车并记为失败。
   */
  void fail();

  /**
   * @brief 计算梯形速度曲线允许的车速。
   * @param[in] cruise 巡航速度，单位 mm/s。
   * @param[in] remaining 剩余距离，单位 mm。
   * @return 不超过 cruise、且能在剩余距离内按减速度停下来的车速。
   */
  static uint32_t speedLimit(uint32_t cruise, int32_t remaining);

  /**
   * @brief 推进原地转向。
   * @param[in] pose 当前位姿。
   * @param[in] rate_deg_s 指令角速度，单位 °/s。
   * @return 转到目标朝向并停稳后返回 true。
   */
  bool stepTurn(const Pose& pose, uint16_t rate_deg_s);

  DriveBase& base_;
  Kind kind_ = Kind::None;
  Phase phase_ = Phase::Moving;
  MoveStatus status_ = MoveStatus::Idle;

  int32_t target_mm_ = 0;     ///< 直线或弧线的目标行程
  float travelled_mm_ = 0.0f; ///< 已经走过的路程（取绝对值）
  int16_t dir_ = 1;           ///< 前进 +1，后退 -1
  uint16_t speed_mm_s_ = 0;   ///< 指令车速
  int16_t omega_mrad_s_ = 0;  ///< 弧线行驶时的角速度
  float target_theta_ = 0.0f; ///< 目标朝向
  uint16_t rate_deg_s_ = 0;   ///< 原地转向的指令角速度

  Pose last_pose_ = {0.0f, 0.0f, 0.0f};
  uint32_t nominal_ms_ = 0; ///< 理论行驶时间
  uint32_t start_us_ = 0;
  uint32_t limit_us_ = 0; ///< 超时时刻
  bool armed_ = false;    ///< 指令已经发出，等待第一次 update()
};