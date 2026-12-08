/**
 * @file src/osa/osa.h
 * @brief OS 适配层接口：周期任务调度、事件队列和临界区。
 * @details
 * 现在是裸机实现（时间触发协作调度加状态机）。改用 FreeRTOS 时只替换本层，
 * 接口保持不变。
 *
 * 规则：周期任务不能阻塞，必须及时返回。中断服务程序只允许调用 eventPost()。
 */
#pragma once

#include <stdint.h>

namespace osa {

/** @brief 周期任务的函数类型，参数是当前的毫秒时间。 */
using TaskFn = void (*)(uint32_t now_ms);

constexpr uint8_t kMaxTasks = 8;        ///< 调度器中最多可以登记的任务数
constexpr uint8_t kEventQueueSize = 16; ///< 事件队列的容量

/** @brief 一个周期任务的运行统计。 */
struct TaskStats {
  uint16_t period_ms; ///< 周期，单位 ms
  uint16_t budget_us; ///< 执行时间预算，单位 µs
  uint32_t last_us;   ///< 最近一次的执行时间，单位 µs
  uint32_t max_us;    ///< 执行时间的最大值，单位 µs
  uint16_t overruns;  ///< 超过预算的次数
};

/**
 * @brief 读取系统运行时间。
 * @return 上电以来的毫秒数，约 49 天后回绕。
 */
uint32_t millis();

/**
 * @brief 读取系统运行时间。
 * @return 上电以来的微秒数，约 71 分钟后回绕。
 */
uint32_t micros();

/**
 * @brief 登记一个周期任务。
 * @param[in] run 任务函数，每个周期调用一次。
 * @param[in] period_ms 周期，单位 ms，必须大于 0。
 * @param[in] budget_us 执行时间预算，单位 µs，用于统计超时。
 * @return 任务表已满或参数不合法时返回 false。
 * @note 任务从登记时刻起，经过一个周期后第一次运行。
 */
bool taskAdd(TaskFn run, uint16_t period_ms, uint16_t budget_us);

/**
 * @brief 查询已经登记的任务数。
 * @return 任务数，最大为 kMaxTasks。
 */
uint8_t taskCount();

/**
 * @brief 读取一个任务的运行统计。
 * @param[in] index 任务编号，从 0 开始。
 * @param[out] out 读出统计值；index 越界时不修改。
 * @return index 越界时返回 false。
 */
bool taskStats(uint8_t index, TaskStats& out);

/**
 * @brief 执行所有已经到期的任务一次。
 * @return 本轮至少执行了一个任务时返回 true。
 */
bool taskRunOnce();

/**
 * @brief 进入调度循环，不再返回。
 * @note 只用于裸机实现；移植到 RTOS 时不使用。
 */
void taskRun();

/**
 * @brief 判断一轮调度是否完成。
 * @return 自上一次调用本函数以来，每个已登记的任务都至少执行过一次时返回 true。
 * @note 用它决定何时喂看门狗。
 */
bool cycleComplete();

/**
 * @brief 向事件队列写入一个事件。
 * @param[in] event 事件码，由上层定义。
 * @param[in] arg 事件参数，可以为 0。
 * @return 队列已满时返回 false，并记下溢出标志。
 * @note 可以在中断服务程序中调用。
 */
bool eventPost(uint8_t event, int16_t arg);

/**
 * @brief 从事件队列取出一个事件。
 * @param[out] event 读出的事件码。
 * @param[out] arg 读出的事件参数。
 * @return 队列为空时返回 false。
 */
bool eventGet(uint8_t& event, int16_t& arg);

/**
 * @brief 读取并清除事件队列的溢出标志。
 * @return 自上一次调用以来发生过溢出时返回 true。
 */
bool eventOverflow();

/**
 * @brief 进入临界区，关闭中断。
 * @note 可以嵌套，必须与 criticalExit() 配对。
 */
void criticalEnter();

/**
 * @brief 退出临界区，恢复进入前的中断状态。
 */
void criticalExit();

/**
 * @brief 清空任务表和事件队列。
 * @note 只用于测试。
 */
void reset();

}  // namespace osa