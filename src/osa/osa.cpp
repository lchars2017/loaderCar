/**
 * @file src/osa/osa.cpp
 * @brief OS 适配层的裸机实现。
 * @details
 * 调度器是一张静态任务表。主循环反复检查当前时间，到期就执行对应的任务。
 * 任务按表中的顺序执行，每个任务必须及时返回。
 */
#include "osa/osa.h"

#include "hal/hal.h"

#if defined(ARDUINO)
#include <Arduino.h>
#endif

namespace osa {
namespace {

/** @brief 调度器任务表中的一行。 */
struct Task {
  TaskFn run;
  uint16_t period_ms;
  uint16_t budget_us;
  uint32_t next_us;   // 下一次运行的时刻
  uint32_t last_us;
  uint32_t max_us;
  uint16_t overruns;
};

Task g_tasks[kMaxTasks];
uint8_t g_task_count = 0;
uint8_t g_ran_mask = 0;  // 上一轮之后已经运行过的任务

/** @brief 事件队列中的一个事件。 */
struct Event {
  uint8_t code;
  int16_t arg;
};

Event g_events[kEventQueueSize];
uint8_t g_event_head = 0;  // 写入位置
uint8_t g_event_tail = 0;  // 读取位置
uint8_t g_event_count = 0;
volatile bool g_event_overflow = false;

#if defined(ARDUINO)
// AVR：保存并恢复 SREG，这样在中断服务程序中调用时也不会改变中断状态。
uint8_t g_crit_save[4];
uint8_t g_crit_depth = 0;
#endif

}  // namespace

uint32_t millis() { return hal::millis(); }
uint32_t micros() { return hal::micros(); }

bool taskAdd(TaskFn run, uint16_t period_ms, uint16_t budget_us) {
  if (run == 0 || period_ms == 0 || g_task_count >= kMaxTasks) return false;
  Task& t = g_tasks[g_task_count++];
  t.run = run;
  t.period_ms = period_ms;
  t.budget_us = budget_us;
  t.next_us = hal::micros() + static_cast<uint32_t>(period_ms) * 1000UL;
  t.last_us = 0;
  t.max_us = 0;
  t.overruns = 0;
  return true;
}

uint8_t taskCount() { return g_task_count; }

bool taskStats(uint8_t index, TaskStats& out) {
  if (index >= g_task_count) return false;
  const Task& t = g_tasks[index];
  out.period_ms = t.period_ms;
  out.budget_us = t.budget_us;
  out.last_us = t.last_us;
  out.max_us = t.max_us;
  out.overruns = t.overruns;
  return true;
}

bool taskRunOnce() {
  bool ran = false;
  for (uint8_t i = 0; i < g_task_count; ++i) {
    Task& t = g_tasks[i];
    uint32_t now = hal::micros();
    // 时间差用无符号数相减计算，计数溢出时结果仍然正确
    if (static_cast<int32_t>(now - t.next_us) < 0) continue;

    uint32_t t0 = hal::micros();
    t.run(hal::millis());
    uint32_t t1 = hal::micros();
    t.last_us = t1 - t0;
    if (t.last_us > t.max_us) t.max_us = t.last_us;
    if (t.last_us > t.budget_us) ++t.overruns;

    // 按计划时刻推进。延误超过一个周期时按当前时间重新对齐，不补跑错过的周期。
    t.next_us += static_cast<uint32_t>(t.period_ms) * 1000UL;
    if (static_cast<int32_t>(t1 - t.next_us) > static_cast<int32_t>(t.period_ms) * 1000) {
      t.next_us = t1 + static_cast<uint32_t>(t.period_ms) * 1000UL;
    }
    g_ran_mask |= static_cast<uint8_t>(1u << i);
    ran = true;
  }
  return ran;
}

void taskRun() {
  for (;;) taskRunOnce();
}

bool cycleComplete() {
  if (g_task_count == 0) return false;
  uint8_t all = static_cast<uint8_t>((1u << g_task_count) - 1u);
  if (static_cast<uint8_t>(g_ran_mask & all) != all) return false;
  g_ran_mask = 0;
  return true;
}

bool eventPost(uint8_t event, int16_t arg) {
  criticalEnter();
  bool ok = g_event_count < kEventQueueSize;
  if (ok) {
    g_events[g_event_head].code = event;
    g_events[g_event_head].arg = arg;
    g_event_head = static_cast<uint8_t>((g_event_head + 1) % kEventQueueSize);
    ++g_event_count;
  } else {
    g_event_overflow = true;
  }
  criticalExit();
  return ok;
}

bool eventGet(uint8_t& event, int16_t& arg) {
  criticalEnter();
  bool ok = g_event_count > 0;
  if (ok) {
    event = g_events[g_event_tail].code;
    arg = g_events[g_event_tail].arg;
    g_event_tail = static_cast<uint8_t>((g_event_tail + 1) % kEventQueueSize);
    --g_event_count;
  }
  criticalExit();
  return ok;
}

bool eventOverflow() {
  criticalEnter();
  bool flag = g_event_overflow;
  g_event_overflow = false;
  criticalExit();
  return flag;
}

void criticalEnter() {
#if defined(ARDUINO)
  uint8_t s = SREG;
  cli();
  g_crit_save[g_crit_depth & 3] = s;
  ++g_crit_depth;
#endif
}

void criticalExit() {
#if defined(ARDUINO)
  --g_crit_depth;
  SREG = g_crit_save[g_crit_depth & 3];
#endif
}

void reset() {
  g_task_count = 0;
  g_ran_mask = 0;
  g_event_head = 0;
  g_event_tail = 0;
  g_event_count = 0;
  g_event_overflow = false;
#if defined(ARDUINO)
  g_crit_depth = 0;
#endif
}

}  // namespace osa
