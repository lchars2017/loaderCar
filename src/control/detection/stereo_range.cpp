/**
 * @file src/control/detection/stereo_range.cpp
 * @brief 两路前向超声波配对的实现：交替触发、配对有效性检查和相对角计算。
 */
#include "control/detection/stereo_range.h"

#include <math.h>

#include "config/calib.h"
#include "config/config.h"

namespace {

/** @brief 配对的两个样本相隔这么多个测量周期以上，就认为它们不是同时测得的。 */
const uint32_t kPairMaxPeriods = 3;

/** @brief 1 rad = 57.29578°，换算成 0.1° 时乘 572.9578。 */
const float kRadToDeg10 = 572.9578f;

/** @brief 0.1° 换算成弧度。 */
const float kDeg10ToRad = 0.00174532925f;

/** @brief 标定后的两路安装几何。 */
struct RangeGeometry {
  float fwd[2];    ///< 有效前向偏移，mm
  float lat[2];    ///< 横向偏移，mm
  float yaw[2];    ///< 安装偏航，rad
  float scale[2];  ///< 距离比例
};

/**
 * @brief 读取两路超声的标定几何。
 * @param[out] g 读出的几何。
 * @return 前向标定有效且几何可用时返回 true；否则调用方走原来的公式。
 */
bool calibratedGeometry(RangeGeometry& g) {
  if (!cal::valid(cal::Category::RangeForward)) return false;
  g.fwd[0] = static_cast<float>(cal::get(cal::Id::range_l_fwd_mm));
  g.fwd[1] = static_cast<float>(cal::get(cal::Id::range_r_fwd_mm));
  g.scale[0] = static_cast<float>(cal::get(cal::Id::range_l_scale_pm)) / 1000.0f;
  g.scale[1] = static_cast<float>(cal::get(cal::Id::range_r_scale_pm)) / 1000.0f;
  if (g.scale[0] < 0.5f || g.scale[1] < 0.5f) return false;

  if (cal::valid(cal::Category::RangeLateralYaw)) {
    g.lat[0] = static_cast<float>(cal::get(cal::Id::range_l_lat_mm));
    g.lat[1] = static_cast<float>(cal::get(cal::Id::range_r_lat_mm));
    g.yaw[0] = static_cast<float>(cal::get(cal::Id::range_l_yaw_deg10)) * kDeg10ToRad;
    g.yaw[1] = static_cast<float>(cal::get(cal::Id::range_r_yaw_deg10)) * kDeg10ToRad;
  } else {
    // 只标了前向偏移时，假设两路平行、左右对称，基线取配置表。
    float baseline = static_cast<float>(cfg::get(cfg::Id::range_baseline_mm));
    if (baseline < 1.0f) return false;
    g.lat[0] = 0.5f * baseline;
    g.lat[1] = -0.5f * baseline;
    g.yaw[0] = 0.0f;
    g.yaw[1] = 0.0f;
  }
  return fabsf(g.lat[0] - g.lat[1]) >= 1.0f;
}

/**
 * @brief 由两路距离和标定几何计算车体中心到墙面的垂直距离与相对角。
 * @param[in] left_mm 左路距离，mm。
 * @param[in] right_mm 右路距离，mm。
 * @param[in] g 标定几何。
 * @param[out] distance_mm 车体中心到墙面的垂直距离，mm。
 * @param[out] angle_rad 相对角，rad。
 */
void correctedReading(uint16_t left_mm, uint16_t right_mm, const RangeGeometry& g, float& distance_mm,
                      float& angle_rad) {
  float s_l = static_cast<float>(left_mm) / g.scale[0];
  float s_r = static_cast<float>(right_mm) / g.scale[1];
  float baseline = g.lat[0] - g.lat[1];
  float theta = 0.0f;
  // 方程两边都含有 θ，迭代两次即可收敛到毫米级。
  for (uint8_t i = 0; i < 2; ++i) {
    float num = s_r * cosf(g.yaw[1] - theta) - s_l * cosf(g.yaw[0] - theta) +
                (g.fwd[1] - g.fwd[0]) * cosf(theta);
    theta = atan2f(num, baseline);
  }
  distance_mm = 0.5f * (s_l * cosf(g.yaw[0] - theta) + g.fwd[0] * cosf(theta) + g.lat[0] * sinf(theta) +
                        s_r * cosf(g.yaw[1] - theta) + g.fwd[1] * cosf(theta) + g.lat[1] * sinf(theta));
  angle_rad = theta;
}

}  // namespace

void StereoRange::begin() {
  probes_[0]->begin();
  probes_[1]->begin();
  next_ = 0;
}

void StereoRange::update(uint32_t now_ms) {
  // 每次只推进一路，两路交替。每一路的探测接口自己判断是否到了触发时间。
  probes_[next_]->update(now_ms);
  next_ = static_cast<uint8_t>(next_ ^ 1);
}

bool StereoRange::validMm(const RangeReading& reading, uint16_t& mm) {
  mm = reading.mm;
  return reading.quality == RangeQuality::Good;
}

bool StereoRange::angleValid() const {
  RangeReading l = left();
  RangeReading r = right();
  uint16_t left_mm = 0;
  uint16_t right_mm = 0;
  if (!validMm(l, left_mm) || !validMm(r, right_mm)) return false;

  // 两个样本必须是前后相继测得的，否则车辆在两次测量之间的运动会让角度失真
  uint32_t gap = l.t_ms > r.t_ms ? l.t_ms - r.t_ms : r.t_ms - l.t_ms;
  uint32_t period = static_cast<uint32_t>(cfg::get(cfg::Id::range_period_ms));
  if (gap > kPairMaxPeriods * period) return false;

  // 距离差太大：两路看到的不是同一个平整参考面
  uint32_t diff = left_mm > right_mm ? left_mm - right_mm : right_mm - left_mm;
  if (diff > static_cast<uint32_t>(cfg::get(cfg::Id::range_pair_max_diff_mm))) return false;

  // 相对角超出波束能够覆盖的范围时，测得的值不可靠
  int32_t angle = angleDeg10();
  int32_t limit = cfg::get(cfg::Id::range_pair_max_angle_deg10);
  return angle <= limit && angle >= -limit;
}

uint16_t StereoRange::distanceMm() const {
  uint16_t left_mm = 0;
  uint16_t right_mm = 0;
  bool left_ok = validMm(left(), left_mm);
  bool right_ok = validMm(right(), right_mm);
  if (left_ok && right_ok) {
    RangeGeometry g;
    if (calibratedGeometry(g)) {
      float distance = 0.0f;
      float angle = 0.0f;
      correctedReading(left_mm, right_mm, g, distance, angle);
      if (distance <= 0.0f) return 0;
      if (distance > 65535.0f) return 65535;
      return static_cast<uint16_t>(distance + 0.5f);
    }
    return static_cast<uint16_t>((static_cast<uint32_t>(left_mm) + right_mm) / 2);
  }
  if (left_ok) return left_mm;
  if (right_ok) return right_mm;
  return 0;
}

int16_t StereoRange::angleDeg10() const {
  RangeReading l = left();
  RangeReading r = right();
  uint16_t left_mm = 0;
  uint16_t right_mm = 0;
  if (!validMm(l, left_mm) || !validMm(r, right_mm)) return 0;
  RangeGeometry g;
  if (calibratedGeometry(g)) {
    float distance = 0.0f;
    float angle = 0.0f;
    correctedReading(left_mm, right_mm, g, distance, angle);
    return static_cast<int16_t>(angle * kRadToDeg10);
  }
  int32_t baseline = cfg::get(cfg::Id::range_baseline_mm);
  if (baseline <= 0) return 0;
  // θ = atan2(dR − dL, b)：右路比左路远时，车头相对参考面顺时针转动
  float angle = atan2f(static_cast<float>(right_mm) - static_cast<float>(left_mm),
                       static_cast<float>(baseline));
  return static_cast<int16_t>(angle * kRadToDeg10);
}

bool StereoRange::isHealthy(uint32_t now_ms) const {
  return probes_[0]->isHealthy(now_ms) && probes_[1]->isHealthy(now_ms);
}

StereoReading readStereo(const StereoRange& stereo) {
  StereoReading out;
  out.angle_deg10 = stereo.angleDeg10();
  out.angle_valid = stereo.angleValid();
  out.distance_mm = stereo.distanceMm();
  out.distance_valid = out.distance_mm != 0 || stereo.left().quality == RangeQuality::Good ||
                       stereo.right().quality == RangeQuality::Good;
  return out;
}
