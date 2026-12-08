/**
 * @file test/support/guarded_alloc.cpp
 * @brief PC 端测试用的堆保护：在每块动态内存的后面放哨兵，用来发现越界写入。
 * @details
 * 嵌入式代码在运行中不使用动态内存，只有测试环境（RobotRig 创建 RobotSystem 时）使用。
 * 每块内存的末尾有 32 个字节的哨兵：释放时检查一次，程序退出时再检查所有还没有释放的内存。
 * 发现哨兵被改写时打印这块内存的大小，方便定位是哪个对象被写坏了。
 */
#include <new>
#include <stdio.h>
#include <stdlib.h>

namespace {

struct alignas(16) Header {  // 块头的大小是 16 的倍数，返回给用户的指针才能满足最大的对齐要求
  size_t size;    // 用户请求的字节数
  Header* next;   // 所有还没有释放的内存串成链表
  unsigned magic; // 用来识别这是本模块分配的内存
};

const unsigned kMagic = 0x5AFE5AFEu;
const size_t kGuardBytes = 32;
const unsigned char kGuardByte = 0xC5;
Header* g_live = 0;
bool g_checked_at_exit = false;

/**
 * @brief 取出用户指针对应的块头。
 * @param[in] ptr operator new 返回的指针。
 * @return 块头的地址；不是本模块分配的内存时返回空指针。
 */
Header* headerOf(void* ptr) {
  Header* h = reinterpret_cast<Header*>(ptr) - 1;
  return h->magic == kMagic ? h : 0;
}

/**
 * @brief 检查一块内存的哨兵。
 * @param[in] h 块头。
 * @return 哨兵完好时返回 true。
 */
bool guardIntact(const Header* h) {
  const unsigned char* guard = reinterpret_cast<const unsigned char*>(h) + sizeof(Header) + h->size;
  for (size_t i = 0; i < kGuardBytes; ++i) {
    if (guard[i] != kGuardByte) return false;
  }
  return true;
}

/**
 * @brief 程序退出时检查所有还没有释放的内存。
 */
void checkAtExit() {
  g_checked_at_exit = true;
  for (const Header* h = g_live; h != 0; h = h->next) {
    if (!guardIntact(h)) {
      printf("HEAP OVERFLOW: 一块 %lu 字节的内存在退出时还没有释放，并且它的哨兵被改写了\n",
             static_cast<unsigned long>(h->size));
    }
  }
}

}  // namespace

/**
 * @brief 分配一块内存，并在末尾写入哨兵。
 * @param[in] size 请求的字节数。
 * @return 指向内存的指针。
 * @throw std::bad_alloc 内存不足时抛出。
 */
void* operator new(size_t size) {
  unsigned char* block = static_cast<unsigned char*>(malloc(sizeof(Header) + size + kGuardBytes));
  if (block == 0) throw std::bad_alloc();
  Header* h = reinterpret_cast<Header*>(block);
  h->size = size;
  h->magic = kMagic;
  h->next = g_live;
  g_live = h;
  for (size_t i = 0; i < kGuardBytes; ++i) block[sizeof(Header) + size + i] = kGuardByte;
  return block + sizeof(Header);
}

/**
 * @brief 释放一块内存，先检查末尾的哨兵有没有被改写。
 * @param[in] ptr 要释放的指针；为空时不做任何事。
 */
void operator delete(void* ptr) noexcept {
  if (ptr == 0) return;
  Header* h = headerOf(ptr);
  if (h == 0) {
    free(ptr);
    return;
  }
  if (!guardIntact(h)) {
    printf("HEAP OVERFLOW: 一块 %lu 字节的内存被写越界了\n", static_cast<unsigned long>(h->size));
  }
  // 从链表中摘除
  Header** link = &g_live;
  while (*link != 0 && *link != h) link = &(*link)->next;
  if (*link != 0) *link = h->next;
  h->magic = 0;
  free(h);
}

/** @brief 释放数组，与释放单个对象相同。 @param[in] ptr 要释放的指针。 */
void operator delete[](void* ptr) noexcept { operator delete(ptr); }

// 编译器知道对象大小时会调用带大小的释放函数，它也必须经过同样的处理
void operator delete(void* ptr, size_t) noexcept { operator delete(ptr); }
void operator delete[](void* ptr, size_t) noexcept { operator delete(ptr); }

namespace test {
/** @brief 安装退出时的检查。在 main() 中调用一次。 */
void installHeapGuard() { atexit(checkAtExit); }
}  // namespace test
