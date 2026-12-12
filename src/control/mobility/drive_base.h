/**
 * @file src/control/mobility/drive_base.h
 * @brief 底盘：差速运动学、加减速限制、轮速到电机输出的换算。
 * @details
 * 车体速度 v（mm/s）和角速度 ω（mrad/s）→ 左右轮速度 → 电机输出（千分比）。
 * 轮距为 B 时：左轮 = v − ω × B / 2，右轮 = v + ω × B / 2。
 */
#pragma once

#include <stdint.h>

#include "control/mobility/odometry.h"
#include "hal/hal.h"

/** @brief 电机标定参数：最小有效输出（死区补偿）和增益。 */
struct WheelCalib {
  int16_t deadband_pm; ///< 刚好能转动时的输出，单位千分比
  int16_t gain_pm;     ///< 车速为最大车速时的输出，单位千分比，不含死区补偿
};

/** @brief 差速底盘。 */
class DriveBase {
 public:
  /**
   * @brief 构造底盘。
   * @param[in] left 左电机。
   * @param[in] right 右电机。
   * @param[in] odom 里程计，不能为空指针。
   */
  DriveBase(hal::DcMotor& left, hal::DcMotor& right, IOdometry* odom);

  /**
   * @brief 更换里程计的实现（例如有了编码器之后）。
   * @param[in] odom 新的里程计，不能为空指针。
   */
  void setOdometry(IOdometry* odom) { odom_ = odom; }

  /**
   * @brief 初始化左右电机，输出设为 0。
   */
  void begin();

  /**
   * @brief 设置左右电机的标定参数。
   * @param[in] left 左电机标定。
   * @param[in] right 右电机标定。
   */
  void setCalib(const WheelCalib& left, const WheelCalib& right);

  /**
   * @brief 设置轮距。
   * @param[in] wheel_base_mm 左右轮中心距，单位 mm。
   */
  void setWheelBaseMm(int16_t wheel_base_mm) { wheel_base_mm_ = wheel_base_mm; }

  /**
   * @brief 设置最大车速，用于轮速到输出的换算。
   * @param[in] max_speed_mm_s 最大车速，单位 mm/s；不大于 0 时忽略。
   */
  void setMaxSpeed(int16_t max_speed_mm_s);

  /**
   * @brief 设置直线行驶的加速度和减速度。
   * @param[in] accel_mm_s2 加速度，单位 mm/s²。
   * @param[in] decel_mm_s2 减速度，单位 mm/s²。
   */
  void setAccel(int16_t accel_mm_s2, int16_t decel_mm_s2);

  /**
   * @brief 设置转向的角加速度和角减速度。
   * @param[in] accel_deg_s2 角加速度，单位 °/s²。
   * @param[in] decel_deg_s2 角减速度，单位 °/s²。
   */
  void setTurnAccel(int16_t accel_deg_s2, int16_t decel_deg_s2);

  /**
   * @brief 设置目标速度。
   * @param[in] v_mm_s 车体速度，单位 mm/s，前进为正。
   * @param[in] omega_mrad_s 角速度，单位 mrad/s，逆时针为正。
   * @note 立即返回，实际速度按加减速度的限制逐渐逼近目标。
   */
  void setTarget(int16_t v_mm_s, int16_t omega_mrad_s);

  /**
   * @brief 设置速度上限。
   * @param[in] per_mille 上限，单位千分比；1000 表示不限制，500 表示目标速度减半。
   * @note 防撞减速使用。
   */
  void setSpeedScale(uint16_t per_mille);

  /**
   * @brief 按加减速限制推进一个控制周期，并更新电机输出和里程计。
   * @param[in] now_us 当前时刻，单位 µs。
   */
  void update(uint32_t now_us);

  /**
   * @brief 立即停止输出，目标速度清零。
   */
  void halt();

  /**
   * @brief 手动调试：绕过速度规划，直接写电机输出。
   * @param[in] left_pm 左电机输出，单位千分比。
   * @param[in] right_pm 右电机输出，单位千分比。
   * @note 之后 update() 不再改写电机，直到下一次 setTarget()。
   */
  void setRawOutput(int16_t left_pm, int16_t right_pm);

  /**
   * @brief 手动调试：单独驱动一个轮子，其余轮子停止。
   * @param[in] wheel 轮子编号：0 右后、1 右前、2 左前、3 左后。
   * @param[in] per_mille 该轮的输出，单位千分比，范围 -1000～1000。
   * @return 编号合法且底层支持单轮控制时返回 true。
   * @note 之后 update() 不再改写电机，直到下一次 setTarget()。
   */
  bool setWheelOutput(uint8_t wheel, int16_t per_mille);

  /**
   * @brief 读取规划后的车体速度。
   * @return 速度，单位 mm/s。
   */
  int16_t vMmS() const { return static_cast<int16_t>(v_um_s_ / 1000); }

  /**
   * @brief 读取规划后的角速度。
   * @return 角速度，单位 mrad/s。
   */
  int16_t omegaMradS() const { return static_cast<int16_t>(w_urad_s_ / 1000); }

  /**
   * @brief 读取当前指令的轮速。
   * @param[in] right true 取右轮，false 取左轮。
   * @return 轮速，单位 mm/s。
   */
  int16_t wheelMmS(bool right) const;

  /**
   * @brief 读取目标车速。
   * @return 目标车速，单位 mm/s。
   */
  int16_t targetVMmS() const { return target_v_mm_s_; }

  /**
   * @brief 判断底盘是否正在运动。
   * @return 实际速度或目标速度不为 0 时返回 true。
   */
  bool isMoving() const;

  /**
   * @brief 读取里程计推算的位姿。
   * @return 当前位姿。
   */
  Pose pose() const { return odom_->pose(); }

  /**
   * @brief 把里程计的位姿设置为指定值。
   * @param[in] p 新的位姿。
   */
  void resetPose(const Pose& p) { odom_->reset(p); }

 private:
  /**
   * @brief 把规划后的车体速度换算成左右轮输出并写入电机。
   */
  void writeMotors();

  hal::DcMotor& left_;
  hal::DcMotor& right_;
  IOdometry* odom_;

  WheelCalib calib_[2] = {{0, 1000}, {0, 1000}}; ///< 0 左，1 右
  int16_t wheel_base_mm_ = 200;
  int32_t max_speed_um_s_ = 300000; ///< 最大车速，单位 µm/s
  int16_t accel_mm_s2_ = 200;
  int16_t decel_mm_s2_ = 300;
  int16_t turn_accel_deg_s2_ = 360;
  int16_t turn_decel_deg_s2_ = 360;
  uint16_t speed_scale_pm_ = 1000;

  int16_t target_v_mm_s_ = 0;
  int16_t target_w_mrad_s_ = 0;
  int32_t v_um_s_ = 0; ///< 规划后的速度，单位 µm/s
  int32_t w_urad_s_ = 0;
  int32_t wheel_um_s_[2] = {0, 0};
  uint32_t last_us_ = 0;
  bool started_ = false;
  bool engaged_ = true; ///< false：处于手动直接输出状态
};