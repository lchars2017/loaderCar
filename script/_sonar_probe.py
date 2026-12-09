"""临时串口探测 v2：等待 bootloader 启动后读 banner，再发命令验证。"""
import sys
import time
import serial

PORT = "COM3"
BAUD = 115200


def read_for(ser, seconds):
    out = b""
    end = time.time() + seconds
    ser.timeout = 0.1
    while time.time() < end:
        chunk = ser.read(512)
        if chunk:
            out += chunk
    return out


def main():
    # 打开串口（可能触发 auto-reset），不要清缓冲
    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    # Mega bootloader 复位后需要时间启动固件；等 4 秒
    time.sleep(1.0)
    boot = read_for(ser, 3.0)
    print("=== after-open (banner?) ===")
    print(repr(boot))
    print(boot.decode("utf-8", "replace"), end="")

    ser.write(b"\r\n")
    time.sleep(0.3)
    echo = read_for(ser, 0.5)
    print("\n=== after CR ===")
    print(echo.decode("utf-8", "replace"), end="")

    ser.write(b"help\r\n")
    help_out = read_for(ser, 1.5)
    print("\n=== help ===")
    print(help_out.decode("utf-8", "replace"), end="")

    ser.write(b"range\r\n")
    range_out = read_for(ser, 4.0)
    print("\n=== range (4s) ===")
    print(repr(range_out))
    print(range_out.decode("utf-8", "replace"), end="")

    ser.write(b"\r\n")
    time.sleep(0.1)
    ser.close()
    print("\n[done]")


if __name__ == "__main__":
    sys.exit(main())