/**
 * @file src/control/detection/range_probe.h
 * @brief 探测接口：周期性测距，检查样本有效性，滤波。
 * @details
 * 样本处理流程：
 *
 *   回波 → 距离换算 → 有效范围检查 → 中值滤波 ─┬─→ raw()：供地标检测
 *                                             └─→ 一阶低通滤波 → filtered()：供距离控制
 *
 * 中值滤波用来剔除孤立的错误样本。低通滤波让距离控制平稳，但会带来滞后，
 * 所以地标检测使用 raw()，距离控制使用 filtered()。
 */
#pragma once

#include <stdint.h>

#include "hal/hal.h"

/** @brief 距离读数的质量。 */
enum class RangeQuality : uint8_t {
  Good = 0,        ///< 正常
  Stale = 1,       ///< 数据过期：一段时间没有新的有效样本
  OutOfWindow = 2, ///< 超出有效范围（最小距离、最大距离）
  NoEcho = 3,      ///< 没有回波
};

/** @brief 一次滤波后的距离读数。 */
struct RangeReading {
  uint16_t mm;          ///< 距离，单位 mm
  RangeQuality quality; ///< 读数质量
  uint32_t t_ms;        ///< 最近一次有效样本的采样时刻
};

/** @brief 周期性测距、样本检查和滤波。 */
class RangeProbe {
 public:
  /**
   * @brief 构造测距模块。
   * @param[in] sensor 测距传感器。
   */
  explicit RangeProbe(hal::RangeSensor& sensor) : sensor_(sensor) {}

  /**
   * @brief 初始化传感器，并读取滤波窗口长度配置。
   */
  void begin();

  /**
   * @brief 由调度器周期调用：到时间就触发，有新样本就处理。
   * @param[in] now_ms 当前时刻，单位 ms。
   */
  void update(uint32_t now_ms);

  /**
   * @brief 读取最近一个样本，不做任何滤波。
   * @details 中值滤波要等窗口里有过半的新样本才会变化，对突然出现的障碍反应慢。
   *          紧急停车用这个读数，由调用方连续确认两次。
   * @return 最近一个样本的读数；还没有样本时质量为 Stale。
   */
  RangeReading latest() const;

  /**
   * @brief 读取中值滤波后的值。
   * @return 距离读数，供地标检测使用。
   */
  RangeReading raw() const;

  /**
   * @brief 读取低通滤波后的值。
   * @return 距离读数，供距离控制使用。
   */
  RangeReading filtered() const;

  /**
   * @brief 判断传感器是否正常。
   * @param[in] now_ms 当前时刻，单位 ms；本实现不使用。
   * @return 连续无回波的次数达到配置的上限时返回 false；上限为 0 时不判断。
   */
  bool isHealthy(uint32_t now_ms) const;

  /**
   * @brief 读取连续无回波的次数。
   * @return 次数。
   */
  uint8_t noEchoCount() const { return no_echo_count_; }

  /**
   * @brief 读取已经处理的样本数。
   * @return 样本数，每来一个新样本加 1。
   */
  uint32_t sampleCount() const { return sample_count_; }

  /**
   * @brief 读取最近一次原始测距样本。
   * @return 原始样本，包括无效和无回波的样本。
   * @note 只在 hasSample() 为 true 时有效。
   */
  hal::RangeSample lastSample() const { return last_sample_; }

  /**
   * @brief 判断是否已经收到过测距样本。
   * @return 收到过样本时返回 true。
   */
  bool hasSample() const { return has_sample_; }

  /**
   * @brief 把回波脉宽换算成距离。
   * @param[in] echo_us 回波脉宽，单位 µs。
   * @return 距离，单位 mm。
   * @note 距离(mm) = echo_us × 343 / 2000（20 °C 时的声速）。
   */
  static uint16_t echoToMm(uint32_t echo_us) {
    return static_cast<uint16_t>(echo_us * 343UL / 2000UL);
  }

 private:
  /**
   * @brief 处理一条新样本。
   * @param[in] s 原始样本。
   */
  void process(const hal::RangeSample& s);

  /**
   * @brief 根据样本年龄把读数标记为过期。
   * @param[in,out] r 要检查的读数。
   */
  void applyStale(RangeReading& r) const;

  /**
   * @brief 计算中值滤波窗口的中值。
   * @return 中值，单位 mm。
   */
  uint16_t median() const;

  static const uint8_t kMaxWindow = 5;

  hal::RangeSensor& sensor_;
  bool begun_ = false;
  bool waiting_ = false; ///< 已经触发，等待结果
  uint32_t last_trigger_ms_ = 0;
  uint32_t now_ms_ = 0;

  uint16_t window_[kMaxWindow] = {0, 0, 0, 0, 0};
  uint8_t window_size_ = 5;
  uint8_t window_count_ = 0; ///< 窗口中有效样本的个数

  uint16_t median_mm_ = 0;
  uint16_t latest_mm_ = 0;          ///< 最近一个样本的距离
  RangeQuality latest_quality_ = RangeQuality::Stale;  ///< 最近一个样本的质量
  uint32_t latest_ms_ = 0;          ///< 最近一个样本的采样时刻
  float filtered_f_ = 0.0f;
  bool filtered_valid_ = false;
  uint32_t valid_ms_ = 0; ///< 最近一次有效样本的采样时刻
  RangeQuality quality_ = RangeQuality::Stale;
  uint8_t no_echo_count_ = 0;
  uint32_t sample_count_ = 0;
  hal::RangeSample last_sample_ = {0, 0, 0}; ///< 最近一次原始样本
  bool has_sample_ = false;                  ///< 已经收到过原始样本
};