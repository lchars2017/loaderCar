"""在 PC 上编译并运行单元测试。

用法：
    python script/host_test.py              编译并运行
    python script/host_test.py --no-run     只编译

测试代码不依赖 Arduino：src/ 中与硬件有关的部分（设备驱动、MCU 服务、main.cpp）
不参与编译，由 test/mock/ 中的模拟实现代替。

编译器按下面的顺序查找：环境变量 CXX、PATH 中的 g++、pip 安装的 ziglang（zig c++）。
"""
import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build" / "host"

# 不参与 PC 端编译的源文件：它们包含 Arduino.h 或负责装配具体的硬件驱动
HOST_EXCLUDED_PARTS = {
    os.path.join("src", "main.cpp"),
    os.path.join("src", "hal", "dev", "dev_drivers.cpp"),
    os.path.join("src", "hal", "mcu", "mcu_services.cpp"),
}


def sources():
    files = []
    for base in (ROOT / "src", ROOT / "test"):
        for path in sorted(base.rglob("*.cpp")):
            rel = path.relative_to(ROOT)
            if rel.parts[0] == "test" and "framework" in rel.parts:
                continue
            if str(rel) in HOST_EXCLUDED_PARTS:
                continue
            files.append(path)
    return files


def find_compiler():
    env = os.environ.get("CXX", "").strip()
    if env:
        return env.split()
    gxx = shutil.which("g++") or shutil.which("clang++")
    if gxx:
        return [gxx]
    try:
        import ziglang  # noqa: F401
    except ImportError:
        sys.exit("找不到 C++ 编译器。请安装 g++，或者执行 pip install ziglang，"
                 "也可以用环境变量 CXX 指定编译器。")
    return [sys.executable, "-m", "ziglang", "c++"]


def main():
    parser = argparse.ArgumentParser(description="编译并运行单元测试")
    parser.add_argument("--no-run", action="store_true", help="只编译，不运行")
    parser.add_argument("--sanitize", action="store_true",
                        help="打开未定义行为检查，用来定位可疑的崩溃")
    parser.add_argument("--filter", default="", help="只运行套件名包含这个字符串的用例")
    args = parser.parse_args()

    compiler = find_compiler()
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / ("host_tests.exe" if os.name == "nt" else "host_tests")
    cmd = compiler + [
        "-std=c++17", "-O1", "-g", "-Wall", "-Wextra", "-Wno-unused-parameter",
        "-I.", "-Isrc", "-Iconfig", "-Itest", "-Itest/unit",
    ] + (["-fsanitize=undefined"] if args.sanitize else []) + [str(p) for p in sources()] + ["-o", str(exe)]
    if os.name == "nt":
        cmd.append("-ldbghelp")  # test_main.cpp 在崩溃时用 dbghelp 打印出错的函数和行号
    print("编译器:", " ".join(compiler))
    result = subprocess.run(cmd, cwd=ROOT)
    if result.returncode != 0:
        sys.exit(result.returncode)
    if args.no_run:
        return
    env = dict(os.environ, TEST_FILTER=args.filter)
    sys.exit(subprocess.run([str(exe)], cwd=ROOT, env=env).returncode)


if __name__ == "__main__":
    main()
