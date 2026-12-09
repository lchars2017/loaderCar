/**
 * @file test/unit/test_range.cpp
 * @brief 探测接口的单元测试：有效范围、中值滤波、低通滤波、数据过期、无回波判断。
 */
#include <vector>

#include "config/config.h"
#include "control/detection/range_probe.h"
#include "mock/mock_hal.h"
#include "test/framework/test.h"

namespace {

// 测距脚本：每次触发按顺序取一个距离（mm），负数表示没有回波
std::vector<double> g_script;
size_t g_index = 0;

/**
 * @brief 按脚本顺序给出一个距离。
 * @return 距离，单位 mm；脚本用完后返回 -1（没有回波）。
 */
double scriptedDistance() {
  if (g_index >= g_script.size()) return -1.0;
  return g_script[g_index++];
}

/** @brief 测距测试环境：模拟传感器和一个测距模块。 */
struct Rig {
  mock::RangeSensor sensor;
  RangeProbe probe;
  uint32_t now_ms = 0;

  /**
   * @brief 装配测试环境。
   * @param[in] script 每次触发依次返回的距离，单位 mm，负数表示没有回波。
   */
  explicit Rig(std::vector<double> script) : probe(sensor) {
    g_script = script;
    g_index = 0;
    cfg::defaults();
    mock::setTimeUs(0);
    sensor.distance = &scriptedDistance;
    probe.begin();
  }

  /**
   * @brief 推进时间，直到处理完下一个样本。
   * @return 取到新样本时返回 true；一直没有新样本时返回 false。
   */
  bool next() {
    uint32_t before = probe.sampleCount();
    for (int i = 0; i < 200; ++i) {
      mock::advanceMs(10);
      now_ms += 10;
      probe.update(now_ms);
      if (probe.sampleCount() != before) return true;
    }
    return false;
  }
};

}  // namespace

TEST(range, steady_distance) {
  Rig r({500, 500, 500, 500, 500});
  CHECK_EQ(0, r.probe.sampleCount());  // 还没有触发
  r.next();
  r.next();
  r.next();
  RangeReading raw = r.probe.raw();
  CHECK_EQ(static_cast<int>(RangeQuality::Good), static_cast<int>(raw.quality));
  CHECK_NEAR(500.0, raw.mm, 1.0);
  CHECK_NEAR(500.0, r.probe.filtered().mm, 1.0);
  CHECK(r.probe.isHealthy(r.now_ms));
}

TEST(range, echo_is_converted_to_distance) {
  // 距离(mm) = echo_us × 343 / 2000
  CHECK_EQ(171, RangeProbe::echoToMm(1000));
  CHECK_EQ(3430, RangeProbe::echoToMm(20000));
}

TEST(range, isolated_outlier_is_removed_by_median_filter) {
  // 第 3 个样本是一个孤立的错误值
  Rig r({500, 500, 3000, 500, 500, 500});
  for (int i = 0; i < 3; ++i) CHECK(r.next());
  CHECK_NEAR(500.0, r.probe.raw().mm, 1.0);  // 中值仍然是 500

  for (int i = 0; i < 3; ++i) CHECK(r.next());
  CHECK_NEAR(500.0, r.probe.raw().mm, 1.0);
}

TEST(range, out_of_window_sample_is_flagged) {
  Rig r({500, 500, 500, 5000});  // 最大有效距离是 4000 mm
  for (int i = 0; i < 3; ++i) CHECK(r.next());
  CHECK(r.next());
  RangeReading raw = r.probe.raw();
  CHECK_EQ(static_cast<int>(RangeQuality::OutOfWindow), static_cast<int>(raw.quality));
  CHECK_NEAR(500.0, raw.mm, 1.0);  // 保留上一次的中值
}

TEST(range, no_echo_is_flagged_and_counts) {
  Rig r({500, 500, 500, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1});
  for (int i = 0; i < 3; ++i) CHECK(r.next());
  CHECK(r.probe.isHealthy(r.now_ms));

  // 连续无回波：上限是 10 次
  for (int i = 0; i < 9; ++i) CHECK(r.next());
  CHECK_EQ(9, r.probe.noEchoCount());
  CHECK(r.probe.isHealthy(r.now_ms));
  CHECK(r.next());
  CHECK_EQ(10, r.probe.noEchoCount());
  CHECK(!r.probe.isHealthy(r.now_ms));
  CHECK_EQ(static_cast<int>(RangeQuality::NoEcho), static_cast<int>(r.probe.raw().quality));

  // 上限为 0 时关闭这个判断
  cfg::set(cfg::Id::range_noecho_limit, 0);
  CHECK(r.probe.isHealthy(r.now_ms));
}

TEST(range, recovers_after_no_echo) {
  Rig r({-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 500, 500, 500});
  for (int i = 0; i < 10; ++i) CHECK(r.next());
  CHECK(!r.probe.isHealthy(r.now_ms));
  r.next();
  CHECK_EQ(0, r.probe.noEchoCount());
  CHECK(r.probe.isHealthy(r.now_ms));
}

TEST(range, low_pass_filter_lags_behind_median) {
  Rig r({500, 500, 500, 500, 500, 200, 200, 200, 200, 200});
  for (int i = 0; i < 6; ++i) CHECK(r.next());
  CHECK_NEAR(500.0, r.probe.filtered().mm, 1.0);
  // 距离突然变小。窗口 5 个样本中要有 3 个新样本，中值才会变化
  r.next();  // 窗口中已有 2 个新样本
  CHECK_NEAR(500.0, r.probe.raw().mm, 1.0);
  r.next();  // 第 3 个新样本
  CHECK_NEAR(200.0, r.probe.raw().mm, 1.0);  // 中值滤波后的值已经下降
  // 低通滤波的值滞后：系数是 0.3，中值每变化一次它更新一次。
  // 更新 1 次：500 × 0.7 + 200 × 0.3 = 410
  CHECK(r.probe.filtered().mm > 200 && r.probe.filtered().mm < 500);
  CHECK_NEAR(410.0, r.probe.filtered().mm, 2.0);
  // 再更新 2 次：500 × 0.7³ + 200 × (1 − 0.7³) ≈ 303
  for (int i = 0; i < 2; ++i) CHECK(r.next());
  CHECK_NEAR(303.0, r.probe.filtered().mm, 3.0);
  for (int i = 0; i < 4; ++i) CHECK(r.next());
  // 每次更新都靠近新数值一些，但总是滞后
  CHECK(r.probe.filtered().mm > 200 && r.probe.filtered().mm < 303);
}

TEST(range, data_becomes_stale_without_samples) {
  Rig r({500, 500, 500});
  CHECK(r.next());
  r.sensor.hang = true;
  CHECK_EQ(static_cast<int>(RangeQuality::Good), static_cast<int>(r.probe.raw().quality));
  // 驱动故障，不再给出任何结果。3 个周期之后数据过期。
  for (int i = 0; i < 25; ++i) {
    mock::advanceMs(10);
    r.now_ms += 10;
    r.probe.update(r.now_ms);
  }
  CHECK_EQ(static_cast<int>(RangeQuality::Stale), static_cast<int>(r.probe.raw().quality));
  CHECK_EQ(static_cast<int>(RangeQuality::Stale), static_cast<int>(r.probe.filtered().quality));
}

TEST(range, measurement_period_is_60ms) {
  Rig r({500, 500, 500});
  CHECK(r.next());
  uint32_t t0 = r.now_ms;
  CHECK(r.next());
  // 两次测量之间至少间隔一个周期（60 ms），避免残余回波的影响
  CHECK(r.now_ms - t0 >= 60);
  CHECK_EQ(2, r.sensor.triggers);
}

TEST(range, last_raw_sample_is_exposed) {
  Rig r({500, -1});
  CHECK(!r.probe.hasSample());

  CHECK(r.next());
  CHECK(r.probe.hasSample());
  CHECK_EQ(static_cast<int>(hal::RangeOk), static_cast<int>(r.probe.lastSample().status));
  CHECK_EQ(2915, r.probe.lastSample().echo_us);

  // 无回波样本也会被保存，供调试命令查看
  CHECK(r.next());
  CHECK_EQ(static_cast<int>(hal::RangeNoEcho), static_cast<int>(r.probe.lastSample().status));
  CHECK_EQ(0, r.probe.lastSample().echo_us);
}
