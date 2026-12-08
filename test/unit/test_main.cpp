/**
 * @file test/unit/test_main.cpp
 * @brief 单元测试的入口：运行全部自动登记的用例，返回失败的检查数。
 */
#include "test/framework/test.h"

namespace test {
/** @brief 安装堆保护的退出检查，见 support/guarded_alloc.cpp。只在 PC 端测试中使用。 */
void installHeapGuard();
}  // namespace test

#ifdef _WIN32
#include <windows.h>
#include <dbghelp.h>

namespace {

/**
 * @brief 把一个地址换算成「函数（源文件:行号）」。
 * @param[in] address 程序中的地址。
 * @return 静态缓冲区中的文本；查不到时返回空字符串。
 * @note 依赖链接时生成在可执行文件旁边的 PDB 文件。
 */
const char* describe(void* address) {
  static char text[512];
  text[0] = 0;
  char symbol_buffer[sizeof(SYMBOL_INFO) + 256] = {};
  SYMBOL_INFO* symbol = reinterpret_cast<SYMBOL_INFO*>(symbol_buffer);
  symbol->SizeOfStruct = sizeof(SYMBOL_INFO);
  symbol->MaxNameLen = 255;
  HANDLE process = GetCurrentProcess();
  static bool initialized = false;
  if (!initialized) {
    initialized = true;
    SymSetOptions(SYMOPT_UNDNAME | SYMOPT_LOAD_LINES);
    char exe_path[MAX_PATH] = {};
    GetModuleFileName(0, exe_path, MAX_PATH);
    SymInitialize(process, 0, TRUE);  // 在可执行文件所在的目录中查找 PDB
    SymLoadModuleEx(process, 0, exe_path, 0, reinterpret_cast<DWORD64>(GetModuleHandle(0)), 0, 0, 0);
  }
  DWORD64 displacement = 0;
  if (!SymFromAddr(process, reinterpret_cast<DWORD64>(address), &displacement, symbol)) return text;

  IMAGEHLP_LINE64 line = {};
  line.SizeOfStruct = sizeof(line);
  DWORD line_offset = 0;
  if (SymGetLineFromAddr64(process, reinterpret_cast<DWORD64>(address), &line_offset, &line)) {
    snprintf(text, sizeof(text), "%s (%s:%lu) + 0x%llx", symbol->Name, line.FileName, line.LineNumber,
             static_cast<unsigned long long>(displacement));
  } else {
    snprintf(text, sizeof(text), "%s + 0x%llx", symbol->Name, static_cast<unsigned long long>(displacement));
  }
  return text;
}

/**
 * @brief 非法内存访问时打印出错的调用栈，指出是哪一行代码。
 * @param[in] info 异常信息。
 * @return 始终返回 EXCEPTION_CONTINUE_SEARCH，交给系统按默认方式处理。
 */
LONG WINAPI reportCrash(PEXCEPTION_POINTERS info) {
  const EXCEPTION_RECORD* record = info->ExceptionRecord;
  // 只处理非法内存访问，忽略调试器发出的其他异常
  if (record->ExceptionCode != 0xC0000005) return EXCEPTION_CONTINUE_SEARCH;
  printf("CRASH: 非法内存访问，地址 0x%p。调用栈：\n", reinterpret_cast<void*>(record->ExceptionInformation[1]));
  void* frames[16];
  WORD count = CaptureStackBackTrace(0, 16, frames, 0);
  for (WORD i = 0; i < count; ++i) {
    const char* where = describe(frames[i]);
    if (where[0] != 0) printf("  #%u %s\n", i, where);
  }
  fflush(stdout);
  return EXCEPTION_CONTINUE_SEARCH;
}

}  // namespace
#endif

/**
 * @brief 程序入口。
 * @return 失败的检查数。
 */
int main() {
  test::installHeapGuard();
#ifdef _WIN32
  AddVectoredExceptionHandler(1, reportCrash);
#endif
  return static_cast<int>(testfw::runAll());
}
