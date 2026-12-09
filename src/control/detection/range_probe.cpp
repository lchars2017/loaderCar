/**
 * @file src/control/detection/range_probe.cpp
 * @brief 测距实现：样本有效性检查、中值滤波、低通滤波和过期判断。
 */
#include "control/detection/range_probe.h"

#include <string.h>

#include "config/config.h"

namespace {
const uint16_t kMedianOf[6] = {0, 0, 0, 1, 1, 2};  // n 个样本的中值位置
}  // namespace

void RangeProbe::begin() {
  sensor_.begin();
  window_size_ = static_cast<uint8_t>(cfg::get(cfg::Id::range_median_n));
  if (window_size_ < 3 || window_size_ > kMaxWindow) window_size_ = kMaxWindow;
  begun_ = true;
  waiting_ = false;
  // 第一次触发的时间提前一个周期，这样 update() 被调用时立即测量
  last_trigger_ms_ = 0;
}

uint16_t RangeProbe::median() const {
  uint16_t sorted[kMaxWindow];
  memcpy(sorted, window_, sizeof(sorted));
  // 插入排序，最多 5 个数
  for (uint8_t i = 1; i < window_count_; ++i) {
    uint16_t v = sorted[i];
    uint8_t j = i;
    while (j > 0 && sorted[j - 1] > v) {
      sorted[j] = sorted[j - 1];
      --j;
    }
    sorted[j] = v;
  }
  return sorted[kMedianOf[window_count_]];
}

void RangeProbe::applyStale(RangeReading& r) const {
  uint32_t stale_ms = static_cast<uint32_t>(cfg::get(cfg::Id::range_stale_periods)) *
                      static_cast<uint32_t>(cfg::get(cfg::Id::range_period_ms));
  // 时间差用无符号数相减计算
  if (r.quality == RangeQuality::Good && now_ms_ - r.t_ms > stale_ms) {
    r.quality = RangeQuality::Stale;
  }
}

RangeReading RangeProbe::latest() const {
  RangeReading r = {latest_mm_, latest_quality_, latest_ms_};
  applyStale(r);
  return r;
}

RangeReading RangeProbe::raw() const {
  RangeReading r = {median_mm_, quality_, valid_ms_};
  applyStale(r);
  return r;
}

RangeReading RangeProbe::filtered() const {
  RangeReading r = {static_cast<uint16_t>(filtered_f_ + 0.5f), quality_, valid_ms_};
  if (!filtered_valid_) r.quality = RangeQuality::Stale;
  applyStale(r);
  return r;
}

bool RangeProbe::isHealthy(uint32_t now_ms) const {
  (void)now_ms;
  uint32_t limit = static_cast<uint32_t>(cfg::get(cfg::Id::range_noecho_limit));
  return limit == 0 || no_echo_count_ < limit;
}

void RangeProbe::process(const hal::RangeSample& s) {
  ++sample_count_;
  last_sample_ = s;
  has_sample_ = true;
  // 回波结束的时刻：触发时刻加上回波往返的时间
  uint32_t sample_ms = last_trigger_ms_ + s.echo_us / 1000UL;
  latest_mm_ = echoToMm(s.echo_us);
  latest_ms_ = sample_ms;

  uint16_t mm = echoToMm(s.echo_us);
  bool in_window = s.status == hal::RangeOk && mm >= static_cast<uint16_t>(cfg::get(cfg::Id::range_min_mm)) &&
                   mm <= static_cast<uint16_t>(cfg::get(cfg::Id::range_max_mm));
  if (!in_window) {
    // 无效样本不进入中值滤波窗口，保留上一次的中值
    quality_ = (s.status == hal::RangeNoEcho) ? RangeQuality::NoEcho : RangeQuality::OutOfWindow;
    if (s.status == hal::RangeNoEcho) {
      latest_quality_ = RangeQuality::NoEcho;
      ++no_echo_count_;
    } else {
      latest_quality_ = RangeQuality::OutOfWindow;
    }
    return;
  }

  no_echo_count_ = 0;
  valid_ms_ = sample_ms;
  quality_ = RangeQuality::Good;
  latest_quality_ = RangeQuality::Good;
  // 新样本写入窗口中最旧的位置
  if (window_count_ < window_size_) {
    window_[window_count_++] = mm;
  } else {
    memmove(window_, window_ + 1, static_cast<size_t>(window_size_ - 1) * sizeof(window_[0]));
    window_[window_size_ - 1] = mm;
  }
  median_mm_ = median();

  // 一阶低通滤波：y += α × (x − y)
  float x = static_cast<float>(median_mm_);
  if (!filtered_valid_) {
    filtered_f_ = x;
    filtered_valid_ = true;
  } else {
    float alpha = static_cast<float>(cfg::get(cfg::Id::range_lpf_alpha_pm)) * 0.001f;
    filtered_f_ += alpha * (x - filtered_f_);
  }
}

void RangeProbe::update(uint32_t now_ms) {
  if (!begun_) return;
  now_ms_ = now_ms;

  uint32_t period = static_cast<uint32_t>(cfg::get(cfg::Id::range_period_ms));

  if (waiting_) {
    hal::RangeSample s;
    if (sensor_.pop(s)) {
      waiting_ = false;
      process(s);
    } else if (now_ms - last_trigger_ms_ > 2 * period) {
      // 驱动没有在规定时间内给出结果：放弃这一次测量，重新触发。
      // 没有新的有效样本，读取时数据会被标记为过期。
      waiting_ = false;
    }
  }

  // 测量周期不小于 60 ms，避免上一次触发的残余回波影响下一次测量
  if (!waiting_ && now_ms - last_trigger_ms_ >= period) {
    last_trigger_ms_ = now_ms;
    waiting_ = true;
    sensor_.trigger();
  }
}
