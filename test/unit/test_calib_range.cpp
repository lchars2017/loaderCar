/**
 * @file test/unit/test_calib_range.cpp
 * @brief 超声标定算法测试：由已知安装几何生成样本，再反演回真值。
 */
#include <math.h>

#include "control/calibration/range_calib.h"
#include "test/framework/test.h"

namespace {

/** @brief 生成样本用的超声安装真值。 */
struct Truth {
  float f_l, f_r;        ///< 有效前向偏移，mm
  float lat_l, lat_r;    ///< 横向偏移，mm
  float yaw_l, yaw_r;    ///< 安装偏航，rad
  float k_l, k_r;        ///< 距离比例
};

/**
 * @brief 按模型生成一路距离。
 * @param[in] d 车体中心到墙面的垂直距离，mm。
 * @param[in] angle_deg10 相对角，0.1°。
 * @param[in] f 有效前向偏移，mm。
 * @param[in] lat 横向偏移，mm。
 * @param[in] yaw 安装偏航，rad。
 * @param[in] k 距离比例。
 * @return 该路距离，mm。
 */
int16_t makeDistance(int16_t d, int16_t angle_deg10, float f, float lat, float yaw, float k) {
  float theta = static_cast<float>(angle_deg10) * 0.00174532925f;
  float s = k * (static_cast<float>(d) - f * cosf(theta) - lat * sinf(theta)) / cosf(yaw - theta);
  return static_cast<int16_t>(s + 0.5f);
}

/**
 * @brief 按真值生成一个采样点。
 * @param[in] d 车体中心到墙面的垂直距离，mm。
 * @param[in] angle_deg10 相对角，0.1°。
 * @param[in] t 真值。
 * @return 采样点。
 */
RangeCalPoint makePoint(int16_t d, int16_t angle_deg10, const Truth& t) {
  RangeCalPoint p;
  p.tape_mm = d;
  p.angle_deg10 = angle_deg10;
  p.left_mm = makeDistance(d, angle_deg10, t.f_l, t.lat_l, t.yaw_l, t.k_l);
  p.right_mm = makeDistance(d, angle_deg10, t.f_r, t.lat_r, t.yaw_r, t.k_r);
  return p;
}

}  // namespace

TEST(calib_range, recovers_ideal_geometry) {
  Truth t = {130.0f, 128.0f, 100.0f, -98.0f, 1.5f * 0.01745329f, -1.0f * 0.01745329f, 1.01f, 0.99f};
  // 3 个正对距离 + 8 个角度样本；角度越多，横向偏移和安装偏航越可观测。
  RangeCalPoint p[11];
  p[0] = makePoint(300, 0, t);
  p[1] = makePoint(500, 0, t);
  p[2] = makePoint(800, 0, t);
  p[3] = makePoint(500, -200, t);
  p[4] = makePoint(500, -150, t);
  p[5] = makePoint(500, -100, t);
  p[6] = makePoint(500, -50, t);
  p[7] = makePoint(500, 50, t);
  p[8] = makePoint(500, 100, t);
  p[9] = makePoint(500, 150, t);
  p[10] = makePoint(500, 200, t);

  RangeCalFit fit;
  CHECK(solveRangeCalibration(p, 11, fit));
  CHECK(fit.forward_valid);
  CHECK(fit.lateral_valid);
  CHECK_NEAR(130.0, fit.fwd_l_mm, 2.0);
  CHECK_NEAR(128.0, fit.fwd_r_mm, 2.0);
  CHECK_NEAR(100.0, fit.lat_l_mm, 5.0);
  CHECK_NEAR(-98.0, fit.lat_r_mm, 5.0);
  CHECK_NEAR(15.0, fit.yaw_l_deg10, 5.0);
  CHECK_NEAR(-10.0, fit.yaw_r_deg10, 5.0);
  CHECK_NEAR(1010.0, fit.scale_l_pm, 10.0);
  CHECK_NEAR(990.0, fit.scale_r_pm, 10.0);
  CHECK(fit.rms_mm < 1.0);
}

TEST(calib_range, forward_only_without_angled_points) {
  Truth t = {130.0f, 128.0f, 100.0f, -98.0f, 0.0f, 0.0f, 1.0f, 1.0f};
  RangeCalPoint p[3];
  p[0] = makePoint(300, 0, t);
  p[1] = makePoint(500, 0, t);
  p[2] = makePoint(800, 0, t);
  RangeCalFit fit;
  CHECK(solveRangeCalibration(p, 3, fit));
  CHECK(fit.forward_valid);
  CHECK(!fit.lateral_valid);
  CHECK_NEAR(130.0, fit.fwd_l_mm, 1.0);
  CHECK_NEAR(128.0, fit.fwd_r_mm, 1.0);
}

TEST(calib_range, small_angle_span_skips_lateral) {
  Truth t = {130.0f, 128.0f, 100.0f, -98.0f, 0.0f, 0.0f, 1.0f, 1.0f};
  RangeCalPoint p[5];
  p[0] = makePoint(300, 0, t);
  p[1] = makePoint(500, 0, t);
  p[2] = makePoint(800, 0, t);
  p[3] = makePoint(500, -50, t);
  p[4] = makePoint(500, 50, t);
  RangeCalFit fit;
  CHECK(solveRangeCalibration(p, 5, fit));
  CHECK(fit.forward_valid);
  CHECK(!fit.lateral_valid);
}

TEST(calib_range, rejects_too_few_points) {
  Truth t = {130.0f, 128.0f, 100.0f, -98.0f, 0.0f, 0.0f, 1.0f, 1.0f};
  RangeCalPoint p[2];
  p[0] = makePoint(300, 0, t);
  p[1] = makePoint(800, 0, t);
  RangeCalFit fit;
  CHECK(!solveRangeCalibration(p, 2, fit));
  CHECK(!fit.forward_valid);
}

TEST(calib_range, tolerates_small_deterministic_noise) {
  Truth t = {130.0f, 128.0f, 100.0f, -98.0f, 0.0f, 0.0f, 1.0f, 1.0f};
  RangeCalPoint p[7];
  p[0] = makePoint(300, 0, t);
  p[1] = makePoint(500, 0, t);
  p[2] = makePoint(800, 0, t);
  p[3] = makePoint(500, -200, t);
  p[4] = makePoint(500, -100, t);
  p[5] = makePoint(500, 100, t);
  p[6] = makePoint(500, 200, t);
  // 每路叠加 -1～+1 mm 的固定误差，模拟量化/声速偏差
  for (uint8_t i = 0; i < 7; ++i) {
    int16_t noise = static_cast<int16_t>((i * 3) % 3) - 1;
    p[i].left_mm = static_cast<int16_t>(p[i].left_mm + noise);
    p[i].right_mm = static_cast<int16_t>(p[i].right_mm - noise);
  }
  RangeCalFit fit;
  CHECK(solveRangeCalibration(p, 7, fit));
  CHECK(fit.forward_valid);
  CHECK_NEAR(130.0, fit.fwd_l_mm, 3.0);
  CHECK_NEAR(128.0, fit.fwd_r_mm, 3.0);
  CHECK(fit.rms_mm < 3.0);
}