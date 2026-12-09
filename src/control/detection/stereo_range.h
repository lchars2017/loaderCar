/**
 * @file src/control/detection/stereo_range.h
 * @brief 两路前向超声波的配对：交替触发，输出平均距离和相对角。
 * @details
 * 左右两个超声波平行安装、相距一个基线。同一时刻只触发一路，两路交替进行，
 * 避免相互串扰。两路都有效并且看到的是同一个平整参考面时，可以根据两路
 * 距离差算出车头与参考面法线的夹角（相对角）：
 *
 *   d = (dL + dR) / 2                     法向距离
 *   θ = atan2(dR − dL, b)                 相对角，b 是基线，右路比左路远时为正
 *
 * 左侧的传感器安装在车体的左侧。车头相对参考面顺时针转过一个角度时，左侧的传感器
 * 离墙面更远，所以相对角为正；逆时针转动时相对角为负。
 *
 * 沿着墙面平移时两路距离都不变，所以横向位置无法用两路超声波测出来。
 */
#pragma once

#include <stdint.h>

#include "control/detection/range_probe.h"

/** @brief 两路前向测距的配对结果和调度。 */
class StereoRange {
 public:
  /**
   * @brief 构造两路测距的配对。
   * @param[in] left 左前一路的探测接口。
   * @param[in] right 右前一路的探测接口。
   */
  StereoRange(RangeProbe& left, RangeProbe& right) : probes_{&left, &right} {}

  /** @brief 初始化两路传感器。 */
  void begin();

  /**
   * @brief 推进一次测量。每次调用只推进一路，左右交替。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @note 调用周期应该等于配置项 range_period_ms（单路的测量窗口）。这样每次调用都触发一路，
   *       两路交替：每路每两个窗口测量一次，配对的两个样本相隔一个窗口（约 60 ms）。
   */
  void update(uint32_t now_ms);

  /** @brief 左路低通滤波后的距离。 */
  RangeReading left() const { return probes_[0]->filtered(); }
  /** @brief 右路低通滤波后的距离。 */
  RangeReading right() const { return probes_[1]->filtered(); }
  /** @brief 左路最近的一个样本，没有经过滤波，供紧急停车使用。 */
  RangeReading leftLatest() const { return probes_[0]->latest(); }
  /** @brief 右路最近的一个样本，没有经过滤波，供紧急停车使用。 */
  RangeReading rightLatest() const { return probes_[1]->latest(); }

  /** @brief 左路中值滤波后的距离，供地标检测使用。 */
  RangeReading leftRaw() const { return probes_[0]->raw(); }
  /** @brief 右路中值滤波后的距离，供地标检测使用。 */
  RangeReading rightRaw() const { return probes_[1]->raw(); }

  /** @brief 左路最近一次原始回波样本。 */
  hal::RangeSample leftSample() const { return probes_[0]->lastSample(); }
  /** @brief 右路最近一次原始回波样本。 */
  hal::RangeSample rightSample() const { return probes_[1]->lastSample(); }
  /** @brief 左路是否已经收到过原始样本。 */
  bool leftHasSample() const { return probes_[0]->hasSample(); }
  /** @brief 右路是否已经收到过原始样本。 */
  bool rightHasSample() const { return probes_[1]->hasSample(); }
  /** @brief 左路连续无回波次数。 */
  uint8_t leftNoEchoCount() const { return probes_[0]->noEchoCount(); }
  /** @brief 右路连续无回波次数。 */
  uint8_t rightNoEchoCount() const { return probes_[1]->noEchoCount(); }
  /** @brief 左路已处理的样本总数。 */
  uint32_t leftSampleCount() const { return probes_[0]->sampleCount(); }
  /** @brief 右路已处理的样本总数。 */
  uint32_t rightSampleCount() const { return probes_[1]->sampleCount(); }

  /**
   * @brief 判断相对角是否可以使用。
   * @return 两路都有效、时间上配对、距离差和相对角都在配置的范围内时返回 true。
   */
  bool angleValid() const;

  /**
   * @brief 两路的平均距离，单位 mm。
   * @return 两路都有效时返回平均值；只有一路有效时返回那一路的距离。
   */
  uint16_t distanceMm() const;

  /**
   * @brief 相对角，单位 0.1°。
   * @return 右路比左路远时为正，表示车头相对参考面顺时针转了一个角度；相对角无效时返回 0。
   */
  int16_t angleDeg10() const;

  /**
   * @brief 判断两路传感器是否都工作正常。
   * @param[in] now_ms 当前时刻，单位 ms。
   * @return 两路都没有连续无回波时返回 true。
   */
  bool isHealthy(uint32_t now_ms) const;

 private:
  /** @brief 取一个通道的有效距离。 @param[in] reading 该通道的读数。 @param[out] mm 距离。 @return 读数有效时返回 true。 */
  static bool validMm(const RangeReading& reading, uint16_t& mm);

  RangeProbe* probes_[2];  ///< 0 左路，1 右路
  uint8_t next_;           ///< 下一次推进哪一路
};

/** @brief 双路测距中「当前有没有可用的距离」。 */
struct StereoReading {
  uint16_t distance_mm;  ///< 平均距离，单位 mm
  bool distance_valid;   ///< 至少一路有效
  int16_t angle_deg10;   ///< 相对角，单位 0.1°
  bool angle_valid;      ///< 相对角可以使用
};

/**
 * @brief 把双路测距的结果整理成一个结构，供调度接口和状态机使用。
 * @param[in] stereo 两路测距的配对。
 * @return 整理后的结果。
 */
StereoReading readStereo(const StereoRange& stereo);
