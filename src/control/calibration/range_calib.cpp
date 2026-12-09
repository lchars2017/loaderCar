/**
 * @file src/control/calibration/range_calib.cpp
 * @brief 两路超声波安装几何的反演：前向回归 + 固定偏航的一维搜索。
 */
#include "control/calibration/range_calib.h"

#include <math.h>

namespace {

const float kDeg10ToRad = 0.00174532925f;  ///< 0.1° 换算成弧度
const float kRadToDeg10 = 572.9578f;       ///< 1 rad 换算成 0.1°
const float kDegToRad = 0.0174532925f;     ///< 1° 换算成弧度

/** @brief 取一路的测量距离。 @param[in] p 采样点。 @param[in] sensor 0 左路，1 右路。 @return 距离，mm。 */
int16_t sensorMm(const RangeCalPoint& p, uint8_t sensor) {
  return sensor == 0 ? p.left_mm : p.right_mm;
}

/**
 * @brief 第一阶段：正对平墙的距离扫描，线性回归求比例和有效前向偏移。
 * @param[in] points 采样点。
 * @param[in] count 采样点个数。
 * @param[in] sensor 0 左路，1 右路。
 * @param[out] k 比例 K，满足 s = K·D − K·f。
 * @param[out] f 有效前向偏移，mm。
 * @return 样本数、距离跨度和比例都满足要求时返回 true。
 */
bool stageForward(const RangeCalPoint* points, uint8_t count, uint8_t sensor, float& k, float& f) {
  float sum_d = 0.0f;
  float sum_s = 0.0f;
  float sum_dd = 0.0f;
  float sum_ds = 0.0f;
  int16_t min_d = 32767;
  int16_t max_d = -32768;
  uint8_t n = 0;
  for (uint8_t i = 0; i < count; ++i) {
    if (points[i].angle_deg10 > 20 || points[i].angle_deg10 < -20) continue;
    float d = static_cast<float>(points[i].tape_mm);
    float s = static_cast<float>(sensorMm(points[i], sensor));
    if (d <= 0.0f || s <= 0.0f) continue;
    sum_d += d;
    sum_s += s;
    sum_dd += d * d;
    sum_ds += d * s;
    if (points[i].tape_mm < min_d) min_d = points[i].tape_mm;
    if (points[i].tape_mm > max_d) max_d = points[i].tape_mm;
    ++n;
  }
  if (n < 3) return false;
  if (static_cast<int16_t>(max_d - min_d) < 200) return false;
  float denom = static_cast<float>(n) * sum_dd - sum_d * sum_d;
  if (fabsf(denom) < 1.0f) return false;
  k = (static_cast<float>(n) * sum_ds - sum_d * sum_s) / denom;
  if (k < 0.8f || k > 1.2f) return false;
  float b = (sum_s - k * sum_d) / static_cast<float>(n);
  f = -b / k;
  return f >= -500.0f && f <= 1000.0f;
}

/**
 * @brief 计算一路的拟合残差均方根。
 * @param[in] points 采样点。
 * @param[in] count 采样点个数。
 * @param[in] sensor 0 左路，1 右路。
 * @param[in] f 有效前向偏移。
 * @param[in] lat 横向偏移。
 * @param[in] yaw 安装偏航，rad。
 * @param[in] scale 距离比例 k。
 * @param[in] lateral 是否使用横向偏移和偏航。
 * @return 残差均方根，mm；没有可用样本时返回很大的值。
 */
float residualRms(const RangeCalPoint* points, uint8_t count, uint8_t sensor, float f, float lat, float yaw,
                  float scale, bool lateral) {
  float sum_err2 = 0.0f;
  uint8_t n = 0;
  for (uint8_t i = 0; i < count; ++i) {
    if (!lateral && (points[i].angle_deg10 > 20 || points[i].angle_deg10 < -20)) continue;
    float theta = static_cast<float>(points[i].angle_deg10) * kDeg10ToRad;
    float s = static_cast<float>(sensorMm(points[i], sensor));
    if (s <= 0.0f) continue;
    float l = lateral ? lat : 0.0f;
    float psi = lateral ? yaw : 0.0f;
    float denom = cosf(psi - theta);
    if (fabsf(denom) < 0.1f) continue;
    float predicted =
        scale * (static_cast<float>(points[i].tape_mm) - f * cosf(theta) - l * sinf(theta)) / denom;
    float err = s - predicted;
    sum_err2 += err * err;
    ++n;
  }
  if (n == 0) return 1.0e6f;
  return sqrtf(sum_err2 / static_cast<float>(n));
}

/**
 * @brief 用高斯消元法解 3×3 线性方程组。
 * @param[in,out] a 3×3 系数矩阵，调用后被破坏。
 * @param[in,out] b 右端向量，调用后保存解。
 * @return 矩阵奇异时返回 false。
 */
bool solve3(float a[3][3], float b[3]) {
  for (uint8_t col = 0; col < 3; ++col) {
    uint8_t pivot = col;
    float best = fabsf(a[col][col]);
    for (uint8_t row = static_cast<uint8_t>(col + 1); row < 3; ++row) {
      float v = fabsf(a[row][col]);
      if (v > best) {
        best = v;
        pivot = row;
      }
    }
    if (best < 1.0e-6f) return false;
    if (pivot != col) {
      for (uint8_t j = 0; j < 3; ++j) {
        float t = a[col][j];
        a[col][j] = a[pivot][j];
        a[pivot][j] = t;
      }
      float t = b[col];
      b[col] = b[pivot];
      b[pivot] = t;
    }
    float diag = a[col][col];
    for (uint8_t j = col; j < 3; ++j) a[col][j] /= diag;
    b[col] /= diag;
    for (uint8_t row = 0; row < 3; ++row) {
      if (row == col) continue;
      float factor = a[row][col];
      if (factor == 0.0f) continue;
      for (uint8_t j = col; j < 3; ++j) a[row][j] -= factor * a[col][j];
      b[row] -= factor * b[col];
    }
  }
  return true;
}

/**
 * @brief 固定安装偏航时，用线性最小二乘求 (k, f, l)。
 * @param[in] points 采样点。
 * @param[in] count 采样点个数。
 * @param[in] sensor 0 左路，1 右路。
 * @param[in] yaw 安装偏航，rad。
 * @param[out] f 有效前向偏移，mm。
 * @param[out] lat 横向偏移，mm。
 * @param[out] scale 距离比例 k。
 * @param[out] rms 残差均方根，mm。
 * @return 解在合法范围内时返回 true。
 * @note 固定 ψ 后，s·cos(ψ−θ) = k·D − k·f·cosθ − k·l·sinθ 对 (k, kf, kl) 是线性的。
 */
bool fitAtYaw(const RangeCalPoint* points, uint8_t count, uint8_t sensor, float yaw, float& f, float& lat,
              float& scale, float& rms) {
  float a[3][3] = {{0}};
  float b[3] = {0};
  uint8_t n = 0;
  for (uint8_t i = 0; i < count; ++i) {
    float theta = static_cast<float>(points[i].angle_deg10) * kDeg10ToRad;
    float s = static_cast<float>(sensorMm(points[i], sensor));
    if (s <= 0.0f) continue;
    float cd = cosf(yaw - theta);
    if (fabsf(cd) < 0.1f) continue;
    float x[3] = {static_cast<float>(points[i].tape_mm), -cosf(theta), -sinf(theta)};
    float y = s * cd;
    for (uint8_t r = 0; r < 3; ++r) {
      b[r] += x[r] * y;
      for (uint8_t c = 0; c < 3; ++c) a[r][c] += x[r] * x[c];
    }
    ++n;
  }
  if (n < 4) return false;
  if (!solve3(a, b)) return false;
  if (b[0] < 0.5f || b[0] > 1.5f) return false;
  scale = b[0];
  f = b[1] / b[0];
  lat = b[2] / b[0];
  if (f < -500.0f || f > 1000.0f || lat < -500.0f || lat > 500.0f || scale < 0.8f || scale > 1.2f) {
    return false;
  }
  rms = residualRms(points, count, sensor, f, lat, yaw, scale, true);
  return true;
}

/**
 * @brief 对一路做安装偏航的一维搜索，并在最优点附近细化。
 * @param[in] points 采样点。
 * @param[in] count 采样点个数。
 * @param[in] sensor 0 左路，1 右路。
 * @param[out] f 有效前向偏移，mm。
 * @param[out] lat 横向偏移，mm。
 * @param[out] yaw 安装偏航，rad。
 * @param[out] scale 距离比例 k。
 * @param[out] rms 残差均方根，mm。
 * @return 找到合法解时返回 true。
 */
bool fitWithYawSearch(const RangeCalPoint* points, uint8_t count, uint8_t sensor, float& f, float& lat,
                      float& yaw, float& scale, float& rms) {
  const float kCoarseStep = 0.5f * kDegToRad;
  const float kCoarseLimit = 15.0f * kDegToRad;
  float best_rms = 1.0e6f;
  float best_yaw = 0.0f;
  float best_f = 0.0f;
  float best_lat = 0.0f;
  float best_scale = 0.0f;
  bool found = false;
  for (int16_t i = -30; i <= 30; ++i) {
    float psi = static_cast<float>(i) * kCoarseStep;
    if (psi < -kCoarseLimit || psi > kCoarseLimit) continue;
    float ff = 0.0f;
    float ll = 0.0f;
    float ss = 0.0f;
    float rr = 0.0f;
    if (!fitAtYaw(points, count, sensor, psi, ff, ll, ss, rr)) continue;
    if (!found || rr < best_rms) {
      found = true;
      best_rms = rr;
      best_yaw = psi;
      best_f = ff;
      best_lat = ll;
      best_scale = ss;
    }
  }
  if (!found) return false;

  // 在最优点附近以 0.05° 细化
  const float kFineStep = 0.05f * kDegToRad;
  for (int8_t i = -10; i <= 10; ++i) {
    float psi = best_yaw + static_cast<float>(i) * kFineStep;
    float ff = 0.0f;
    float ll = 0.0f;
    float ss = 0.0f;
    float rr = 0.0f;
    if (!fitAtYaw(points, count, sensor, psi, ff, ll, ss, rr)) continue;
    if (rr < best_rms) {
      best_rms = rr;
      best_f = ff;
      best_lat = ll;
      best_scale = ss;
      best_yaw = psi;
    }
  }
  f = best_f;
  lat = best_lat;
  yaw = best_yaw;
  scale = best_scale;
  rms = best_rms;
  return true;
}

/**
 * @brief 判断角度样本是否足够反演横向偏移和安装偏航。
 * @param[in] points 采样点。
 * @param[in] count 采样点个数。
 * @return 至少 2 个 |angle| ≥ 5°、跨度 ≥ 15° 且正负都有时返回 true。
 */
bool enoughAngles(const RangeCalPoint* points, uint8_t count) {
  int16_t min_angle = 32767;
  int16_t max_angle = -32768;
  uint8_t n = 0;
  bool positive = false;
  bool negative = false;
  for (uint8_t i = 0; i < count; ++i) {
    int16_t angle = points[i].angle_deg10;
    if (angle > -50 && angle < 50) continue;
    if (angle < min_angle) min_angle = angle;
    if (angle > max_angle) max_angle = angle;
    positive = positive || angle > 0;
    negative = negative || angle < 0;
    ++n;
  }
  return n >= 2 && positive && negative && static_cast<int16_t>(max_angle - min_angle) >= 150;
}

}  // namespace

bool solveRangeCalibration(const RangeCalPoint* points, uint8_t count, RangeCalFit& out) {
  out = RangeCalFit{};
  if (points == 0 || count < 3) return false;

  float k_l = 0.0f;
  float k_r = 0.0f;
  float f_l = 0.0f;
  float f_r = 0.0f;
  if (!stageForward(points, count, 0, k_l, f_l)) return false;
  if (!stageForward(points, count, 1, k_r, f_r)) return false;

  float lat_l = 0.0f;
  float lat_r = 0.0f;
  float yaw_l = 0.0f;
  float yaw_r = 0.0f;
  float scale_l = k_l;
  float scale_r = k_r;
  bool lateral = false;
  if (enoughAngles(points, count)) {
    float rms_l = 0.0f;
    float rms_r = 0.0f;
    bool ok_l = fitWithYawSearch(points, count, 0, f_l, lat_l, yaw_l, scale_l, rms_l);
    bool ok_r = fitWithYawSearch(points, count, 1, f_r, lat_r, yaw_r, scale_r, rms_r);
    lateral = ok_l && ok_r && rms_l <= 3.0f && rms_r <= 3.0f;
    if (!lateral) {
      // 联合拟合不稳定时退回只标前向偏移。
      f_l = 0.0f;
      f_r = 0.0f;
      if (!stageForward(points, count, 0, k_l, f_l)) return false;
      if (!stageForward(points, count, 1, k_r, f_r)) return false;
      scale_l = k_l;
      scale_r = k_r;
      lat_l = lat_r = yaw_l = yaw_r = 0.0f;
    }
  }

  out.fwd_l_mm = f_l;
  out.fwd_r_mm = f_r;
  out.lat_l_mm = lat_l;
  out.lat_r_mm = lat_r;
  out.yaw_l_deg10 = yaw_l * kRadToDeg10;
  out.yaw_r_deg10 = yaw_r * kRadToDeg10;
  out.scale_l_pm = scale_l * 1000.0f;
  out.scale_r_pm = scale_r * 1000.0f;
  out.lateral_valid = lateral;
  out.forward_valid = true;

  float rms_l = residualRms(points, count, 0, f_l, lat_l, yaw_l, scale_l, lateral);
  float rms_r = residualRms(points, count, 1, f_r, lat_r, yaw_r, scale_r, lateral);
  out.rms_mm = rms_l > rms_r ? rms_l : rms_r;
  return out.rms_mm <= 3.0f;
}