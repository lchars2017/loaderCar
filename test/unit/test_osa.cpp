/**
 * @file test/unit/test_osa.cpp
 * @brief OS 适配层的单元测试：调度器和事件队列，时钟由测试代码推进。
 */
#include "mock/mock_hal.h"
#include "osa/osa.h"
#include "test/framework/test.h"

namespace {

/** @brief 复位虚拟时钟和调度器。 */
void setUp() {
  mock::setTimeUs(0);
  osa::reset();
}

/**
 * @brief 推进时间并执行到期的任务。
 * @param[in] ms 时长，单位 ms；每经过 1 ms 执行一次到期的任务。
 */
void runMs(uint32_t ms) {
  for (uint32_t i = 0; i < ms; ++i) {
    mock::advanceMs(1);
    while (osa::taskRunOnce()) {
    }
  }
}

}  // namespace

TEST(osa, task_runs_at_its_period) {
  setUp();
  static uint32_t count = 0;
  count = 0;
  CHECK(osa::taskAdd([](uint32_t) { ++count; }, 10, 100));
  CHECK_EQ(1, osa::taskCount());

  runMs(9);
  CHECK_EQ(0, count);   // 一个周期之后才第一次运行
  runMs(1);
  CHECK_EQ(1, count);
  runMs(20);
  CHECK_EQ(3, count);
}

TEST(osa, late_task_realigns_without_catch_up) {
  setUp();
  static uint32_t count = 0;
  count = 0;
  osa::taskAdd([](uint32_t) { ++count; }, 10, 100);

  runMs(10);
  CHECK_EQ(1, count);
  // 任务延误了 95 ms（相当于程序被卡住）：只运行一次，然后按当前时间重新对齐
  mock::advanceMs(95);
  while (osa::taskRunOnce()) {
  }
  CHECK_EQ(2, count);
  runMs(9);
  CHECK_EQ(2, count);
  runMs(1);
  CHECK_EQ(3, count);
}

TEST(osa, overrun_is_counted) {
  setUp();
  // 这个任务自己消耗 500 µs，而预算只有 100 µs
  CHECK(osa::taskAdd([](uint32_t) { mock::advanceUs(500); }, 10, 100));
  runMs(11);
  osa::TaskStats s;
  CHECK(osa::taskStats(0, s));
  CHECK(s.last_us >= 500);
  CHECK_EQ(1, s.overruns);
  CHECK_EQ(10, s.period_ms);
}

TEST(osa, task_table_is_bounded) {
  setUp();
  for (uint8_t i = 0; i < osa::kMaxTasks; ++i) CHECK(osa::taskAdd([](uint32_t) {}, 10, 100));
  CHECK(!osa::taskAdd([](uint32_t) {}, 10, 100));  // 表已满
  CHECK(!osa::taskAdd(0, 10, 100));
  CHECK(!osa::taskAdd([](uint32_t) {}, 0, 100));  // 周期不能为 0
}

TEST(osa, event_queue_is_fifo_and_reports_overflow) {
  setUp();
  for (uint8_t i = 0; i < osa::kEventQueueSize; ++i) {
    CHECK(osa::eventPost(i, static_cast<int16_t>(100 + i)));
  }
  CHECK(!osa::eventPost(99, 0));  // 队列满：第 17 个事件被丢弃
  CHECK(osa::eventOverflow());    // 并记下溢出标志
  CHECK(!osa::eventOverflow());   // 读取之后标志被清除

  uint8_t event = 0;
  int16_t arg = 0;
  for (uint8_t i = 0; i < osa::kEventQueueSize; ++i) {
    CHECK(osa::eventGet(event, arg));
    CHECK_EQ(i, event);
    CHECK_EQ(100 + i, arg);
  }
  CHECK(!osa::eventGet(event, arg));  // 队列已经取空
  // 取空之后可以继续使用
  CHECK(osa::eventPost(7, -1));
  CHECK(osa::eventGet(event, arg));
  CHECK_EQ(7, event);
  CHECK_EQ(-1, arg);
}

TEST(osa, cycle_complete_requires_every_task) {
  setUp();
  static uint32_t a = 0, b = 0;
  a = b = 0;
  osa::taskAdd([](uint32_t) { ++a; }, 10, 100);
  osa::taskAdd([](uint32_t) { ++b; }, 30, 100);
  CHECK(!osa::cycleComplete());  // 还没有任务运行过
  runMs(10);
  CHECK(!osa::cycleComplete());  // 只有第一个任务运行过
  runMs(20);
  CHECK(osa::cycleComplete());   // 两个任务都运行过
  CHECK(!osa::cycleComplete());  // 标志只报告一次
  runMs(10);
  CHECK(!osa::cycleComplete());  // 第二个任务要等到下一个周期
}
