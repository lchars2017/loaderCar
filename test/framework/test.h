/**
 * @file test/framework/test.h
 * @brief 单元测试的最小框架，不依赖任何第三方库。
 * @details
 *   TEST(套件, 用例) { CHECK(...); CHECK_EQ(...); CHECK_NEAR(...); }
 *
 * 一个用例中可以有多个检查，失败时继续执行后面的检查，最后统一报告。
 * 用例通过静态对象自动登记，test_main.cpp 调用 testfw::runAll() 运行全部用例。
 */
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

namespace testfw {

/** @brief 测试用例的函数类型。 */
typedef void (*CaseFn)();

/** @brief 一个测试用例：套件名、用例名和执行函数。 */
struct Case {
  const char* suite;
  const char* name;
  CaseFn fn;
};

/**
 * @brief 访问用例数组。
 * @return 用例数组指针的引用。
 */
inline Case*& cases() {
  static Case* storage = 0;
  return storage;
}

/**
 * @brief 访问已登记的用例数。
 * @return 用例数的引用。
 */
inline uint32_t& caseCount() {
  static uint32_t count = 0;
  return count;
}

/**
 * @brief 访问失败的检查数。
 * @return 失败检查数的引用。
 */
inline uint32_t& failedChecks() {
  static uint32_t count = 0;
  return count;
}

/**
 * @brief 登记一个测试用例。
 * @param[in] suite 套件名称。
 * @param[in] name 用例名称。
 * @param[in] fn 用例函数。
 * @return 用例表已满时返回 false。
 */
inline bool registerCase(const char* suite, const char* name, CaseFn fn) {
  static Case storage[256];
  if (caseCount() >= 256) return false;
  storage[caseCount()++] = Case{suite, name, fn};
  cases() = storage;
  return true;
}

/**
 * @brief 判断一个套件是否被选中运行。
 * @param[in] suite 套件名。
 * @param[in] filter 逗号分隔的套件名列表；为空指针时选中全部套件。
 * @return 套件名包含列表中的某一项时返回 true。
 */
inline bool suiteSelected(const char* suite, const char* filter) {
  if (filter == 0 || *filter == 0) return true;
  size_t len = strlen(suite);
  const char* p = filter;
  while (*p != 0) {
    const char* comma = strchr(p, ',');
    size_t n = comma != 0 ? static_cast<size_t>(comma - p) : strlen(p);
    if (n > 0 && n <= len && strncmp(p, suite, n) == 0) return true;
    p = comma != 0 ? comma + 1 : p + n;
  }
  return false;
}

/**
 * @brief 报告一个失败的检查。
 * @param[in] file 源文件。
 * @param[in] line 行号。
 * @param[in] what 检查表达式的文本。
 */
inline void fail(const char* file, int line, const char* what) {
  ++failedChecks();
  printf("    FAIL %s:%d  %s\n", file, line, what);
}

/**
 * @brief 报告一个数值比较失败的检查。
 * @param[in] file 源文件。
 * @param[in] line 行号。
 * @param[in] what 检查表达式的文本。
 * @param[in] expected 期望值。
 * @param[in] actual 实际值。
 */
inline void failEq(const char* file, int line, const char* what, double expected, double actual) {
  ++failedChecks();
  printf("    FAIL %s:%d  %s\n         expected: %.6g\n         actual:   %.6g\n", file, line, what, expected, actual);
}

/**
 * @brief 运行全部用例并打印结果。
 * @return 失败的检查数。
 */
inline uint32_t runAll() {
  uint32_t failed_cases = 0;  // 有失败检查的用例数
  const char* last_suite = "";
  for (uint32_t i = 0; i < caseCount(); ++i) {
    const Case& c = cases()[i];
    // 设置了环境变量 TEST_FILTER 时，只运行套件名包含这个字符串的用例；
    // 多个套件名之间用逗号分隔
    const char* filter = getenv("TEST_FILTER");
    if (filter != 0 && !suiteSelected(c.suite, filter)) continue;
    if (c.suite != last_suite) {  // 套件名是字符串常量，同一个套件共用同一个指针
      printf("[ %s ]\n", c.suite);
      last_suite = c.suite;
    }
    uint32_t before = failedChecks();
    fflush(stdout);  // 输出被重定向到文件时先刷新，用例崩溃时能看到是哪一个
    c.fn();
    bool ok = failedChecks() == before;
    printf("  %s %s\n", ok ? "  ok " : "FAIL", c.name);
    if (!ok) ++failed_cases;
  }
  printf("\n%u cases, %u cases failed, %u failed checks\n", static_cast<unsigned>(caseCount()),
         static_cast<unsigned>(failed_cases), static_cast<unsigned>(failedChecks()));
  return failedChecks();
}

}  // namespace testfw

#define TEST(suite, name)                                                   \
  static void suite##_##name##_body();                                      \
  static bool suite##_##name##_registered = testfw::registerCase(#suite, #name, &suite##_##name##_body); \
  static void suite##_##name##_body()

#define CHECK(cond)                                                  \
  do {                                                               \
    if (!(cond)) testfw::fail(__FILE__, __LINE__, #cond);            \
  } while (false)

// 比较整数（包括枚举，调用时加上 static_cast<int>）
#define CHECK_EQ(expected, actual)                                                  \
  do {                                                                              \
    long long e_ = static_cast<long long>(expected);                               \
    long long a_ = static_cast<long long>(actual);                                 \
    if (e_ != a_) testfw::failEq(__FILE__, __LINE__, #actual " == " #expected,      \
                                 static_cast<double>(e_), static_cast<double>(a_)); \
  } while (false)

#define CHECK_NEAR(expected, actual, tol)                                            \
  do {                                                                               \
    double e_ = static_cast<double>(expected);                                      \
    double a_ = static_cast<double>(actual);                                        \
    if (fabs(a_ - e_) > (tol)) testfw::failEq(__FILE__, __LINE__,                   \
                                             #actual " ~= " #expected, e_, a_);    \
  } while (false)
