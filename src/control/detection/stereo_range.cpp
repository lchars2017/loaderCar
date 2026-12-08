/**
 * @file src/control/detection/stereo_range.cpp
 * @brief 两路前向超声波配对的实现：交替触发、配对有效性检查和相对角计算。
 */
#include "control/detection/stereo_range.h"

#include <math.h>

#include "config/config.h"

namespace {

/** @brief 配对的两个样本相隔这么多个测量周期以上，就认为它们不是同时测得的。 */
const uint32_t kPairMaxPeriods = 3;

/** @brief 1 rad = 57.29578°，换算成 0.1° 时乘 572.9578。 */
const float kRadToDeg10 = 572.9578f;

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
  if (left_ok && right_ok) return static_cast<uint16_t>((static_cast<uint32_t>(left_mm) + right_mm) / 2);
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
