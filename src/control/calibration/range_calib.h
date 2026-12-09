/**
 * @file src/control/calibration/range_calib.h
 * @brief 两路超声波的半自动标定：由平墙距离和已知相对角反演安装几何。
 * @details
 * 模型（车体系，+x 车头、+y 左）：
 *
 *   s_i = k_i · (D − f_i·cosθ − l_i·sinθ) / cos(ψ_i − θ)
 *
 * 其中 s_i 是第 i 路测得的距离，D 是车体中心到平墙的垂直距离，θ 是墙面法线
 * 相对车头的夹角，f_i 是有效前向偏移（含电子延时），l_i 是横向偏移，
 * ψ_i 是安装偏航，k_i 是距离比例。
 *
 * 分两阶段求解：
 *   1. θ≈0 的多个已知距离 → 每路的线性回归，得到 K_i 和 f_i；
 *   2. 非零角度的样本 → 关于 (l_i, tanψ_i) 的线性最小二乘，再回代得到 ψ_i、k_i。
 *
 * 只测墙面距离时，传感器电子延时和安装前向偏移不可分离，因此 f_i 定义为
 * 「有效前向偏移」，不单独输出 bias。
 */
#pragma once

#include <stdint.h>

/** @brief 一个超声标定采样点。 */
struct RangeCalPoint {
  int16_t tape_mm;    ///< 卷尺测得的车体中心到墙面的垂直距离，mm
  int16_t angle_deg10; ///< 车头相对墙面法线的夹角，0.1°；右路更远时为正
  int16_t left_mm;    ///< 左路距离，mm
  int16_t right_mm;   ///< 右路距离，mm
};

/** @brief 超声标定的反演结果。 */
struct RangeCalFit {
  float fwd_l_mm;       ///< 左路有效前向偏移，mm
  float fwd_r_mm;       ///< 右路有效前向偏移，mm
  float lat_l_mm;       ///< 左路横向偏移，mm；lateral_valid 为 false 时无效
  float lat_r_mm;       ///< 右路横向偏移，mm；lateral_valid 为 false 时无效
  float yaw_l_deg10;    ///< 左路安装偏航，0.1°；lateral_valid 为 false 时无效
  float yaw_r_deg10;    ///< 右路安装偏航，0.1°；lateral_valid 为 false 时无效
  float scale_l_pm;     ///< 左路距离比例，千分比
  float scale_r_pm;     ///< 右路距离比例，千分比
  float rms_mm;         ///< 拟合残差的均方根，mm
  bool forward_valid;   ///< 前向偏移和比例有效
  bool lateral_valid;   ///< 横向偏移和安装偏航有效
};

/**
 * @brief 由采样点反演两路超声波的安装几何。
 * @param[in] points 采样点数组。
 * @param[in] count 采样点个数。
 * @param[out] out 反演结果。
 * @return 第一阶段（前向偏移和比例）求解成功时返回 true。
 * @note 第二阶段需要至少 2 个 |angle| ≥ 5° 的样本、角度跨度 ≥ 15° 且正负都有；
 *       条件不足时只给出 forward_valid，lateral_valid 为 false。
 * @warning 调用方应保证每个点都是静止、两路都有效、看到同一面平墙的样本。
 */
bool solveRangeCalibration(const RangeCalPoint* points, uint8_t count, RangeCalFit& out);