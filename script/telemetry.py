"""记录小车的二进制遥测，保存成 CSV，并可以画图。

用法：
    python script/telemetry.py --port COM3 --out run.csv            # 记录，直到按 Ctrl+C
    python script/telemetry.py --port COM3 --out run.csv --seconds 30
    python script/telemetry.py --port COM3 --out run.csv --send "start"
    python script/telemetry.py --port COM3 --out run.csv --plot     # 记录后画图（需要 matplotlib）
    python script/telemetry.py --demo --out demo.csv                # 不接小车，自检解析

连接之后脚本会发送 `log bin`，小车每 20 ms 发送一帧遥测，另外还会发送事件帧。
帧格式见 src/app/console/serial_console.h：

    遥测帧  [0xA5][0x5A][31][数据 31 字节][CRC]
    事件帧  [0xA5][0x5B][3][事件][参数低字节][参数高字节][CRC]

多字节数值都是小端序。CRC 覆盖「长度」和「数据」，多项式 0x07，初始值 0。
串口发送缓冲区放不下的帧会被丢弃，所以记录中可能缺少个别帧。
"""
import argparse
import csv
import struct
import sys
import time

TELEMETRY_HEADER = b"\xA5\x5A"
EVENT_HEADER = b"\xA5\x5B"
CRC_START = 2  # CRC 覆盖的起点：长度字节

# t_ms(u32) v(i16) omega(i16) range(u16) quality(u8) joints[4](i16) x_mm(i32) y_mm(i32)
# heading_deg10(i16) state(u8) fault(u8)
PAYLOAD = struct.Struct("<IhhHB4hiihBB")
EVENT = struct.Struct("<BBh")  # 长度、事件、参数

STATE_NAMES = ["INIT", "SELF_CHECK", "STANDBY", "GO_TO_B", "ALIGN_B", "SCOOP", "GO_TO_C", "ALIGN_C", "DUMP",
               "RETURN", "FINISHED", "FAULT"]
QUALITY_NAMES = ["good", "stale", "out_of_window", "no_echo"]
EVENT_NAMES = ["", "STATE", "FAULT", "FAULT_CLEARED", "MISSION_DONE", "MOVE_DONE", "MOVE_FAILED", "BUCKET_DONE",
               "BUCKET_FAILED", "LANDMARK", "SEQUENCE_DONE", "PARAMS_SAVED"]

COLUMNS = ["t_ms", "state", "fault", "v_mm_s", "omega_mrad_s", "range_mm", "quality", "joint0", "joint1", "joint2",
           "joint3", "x_mm", "y_mm", "heading_deg10"]


def crc8(data):
    """计算 CRC-8（多项式 0x07，初始值 0），与小车上的 SerialConsole::crc8 相同。"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Decoder:
    """从字节流中解析遥测帧和事件帧。每解析出一帧，就调用相应的回调。"""

    def __init__(self, on_sample, on_event, on_text=None):
        self.buffer = b""
        self.on_sample = on_sample
        self.on_event = on_event
        self.on_text = on_text

    def feed(self, data):
        """送入收到的字节。文本行（以换行结束的可打印字符）原样交给 on_text。"""
        self.buffer += data
        self._take_text()
        while True:
            index = self._find_frame()
            if index < 0:
                break
            self.buffer = self.buffer[index:]
            if not self._parse_one():
                break

    def _take_text(self):
        # 帧头之前的内容是文字（命令的回复、文字遥测、事件行）
        if TELEMETRY_HEADER not in self.buffer and EVENT_HEADER not in self.buffer:
            if self.on_text and self.buffer.endswith(b"\n"):
                self.on_text(self.buffer.decode("utf-8", errors="replace").rstrip("\r\n"))
                self.buffer = b""
            return
        head = min(i for i in (self.buffer.find(TELEMETRY_HEADER), self.buffer.find(EVENT_HEADER)) if i >= 0)
        if head > 0 and self.on_text:
            for line in self.buffer[:head].split(b"\n"):
                if line.strip():
                    self.on_text(line.decode("utf-8", errors="replace").rstrip("\r"))
        self.buffer = self.buffer[head:]

    def _find_frame(self):
        """返回第一帧的起始位置；没有找到帧头时返回 -1，并丢弃帧头之前无用的字节。"""
        candidates = [i for i in (self.buffer.find(TELEMETRY_HEADER), self.buffer.find(EVENT_HEADER)) if i >= 0]
        if not candidates:
            # 只保留可能是半个帧头的最后一个字节
            self.buffer = self.buffer[-1:] if self.buffer.endswith(b"\xA5") else b""
            return -1
        return min(candidates)

    def _parse_one(self):
        buf = self.buffer
        if len(buf) < 3:
            return False
        length = buf[2]
        total = 3 + length + 1  # 帧头 2 + 长度 1 + 数据 + CRC 1
        if length not in (PAYLOAD.size, EVENT.size - 1) or buf[:2] not in (TELEMETRY_HEADER, EVENT_HEADER):
            self.buffer = buf[2:]  # 不是合法的帧头：跳过，继续寻找
            return True
        if len(buf) < total:
            return False  # 还没有收完整
        frame, self.buffer = buf[:total], buf[total:]
        if crc8(frame[CRC_START:-1]) != frame[-1]:
            return True  # CRC 不对：丢弃这一帧
        if buf[:2] == TELEMETRY_HEADER:
            self.on_sample(*PAYLOAD.unpack(frame[3:-1]))
        else:
            self.on_event(*EVENT.unpack(frame[2:-1])[1:])
        return True


def make_sample(t_ms, v=0.0, heading=0.0, state=3):
    """生成一帧合成的遥测，用于 --demo 自检。t_ms 单位 ms，v 单位 mm/s。"""
    x = int(v * t_ms / 1000)
    payload = PAYLOAD.pack(t_ms, int(v), 0, 1200 - x, 0, 0, 0, 0, 0, x, 0, int(heading * 10) % 3600, state, 0)
    frame = TELEMETRY_HEADER + bytes([len(payload)]) + payload
    return frame + bytes([crc8(frame[CRC_START:])])


def run_demo(path):
    """不接小车，用合成的数据走一遍解析和写文件的流程。"""
    rows = []
    decoder = Decoder(lambda *s: rows.append(s), lambda e, a: print("事件 %s %d" % (EVENT_NAMES[e], a)))
    for i in range(250):
        decoder.feed(make_sample(i * 20, v=200 if 20 < i < 150 else 0))
    write_csv(path, rows)
    print("已写入 %s（%d 帧）" % (path, len(rows)))


def write_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(COLUMNS)
        # 每帧的字段依次是：t v omega range quality j0 j1 j2 j3 x y heading state fault
        for s in rows:
            writer.writerow([s[0], STATE_NAMES[s[12]] if s[12] < len(STATE_NAMES) else s[12], s[13], s[1], s[2],
                             s[3], QUALITY_NAMES[s[4]] if s[4] < len(QUALITY_NAMES) else s[4], s[5], s[6], s[7],
                             s[8], s[9], s[10], s[11]])


def record(port, baud, seconds, command, out):
    import serial  # pyserial，随 PlatformIO 一起安装

    rows = []
    events = []
    decoder = Decoder(lambda *s: rows.append(s),
                      lambda e, a: events.append((len(rows), e, a)),
                      lambda line: print("  " + line))
    with serial.Serial(port, baud, timeout=1) as link:
        link.reset_input_buffer()
        if command:
            link.write((command + "\r\n").encode("ascii"))
        link.write(b"log bin\r\n")
        print("正在记录，按 Ctrl+C 结束。")
        start = time.time()
        try:
            while seconds is None or time.time() - start < seconds:
                data = link.read(4096)
                if data:
                    decoder.feed(data)
                elif rows:
                    print("  警告：1 s 内没有收到遥测。确认小车已经上电，串口号 %s 是否正确。" % port)
        except KeyboardInterrupt:
            pass
        link.write(b"log off\r\n")
    write_csv(out, rows)
    for index, code, arg in events:
        name = EVENT_NAMES[code] if code < len(EVENT_NAMES) else str(code)
        if code == 1 and arg < len(STATE_NAMES):
            name += " " + STATE_NAMES[arg]
        print("第 %d 帧之后的事件：%s %d" % (index, name, arg))
    print("已写入 %s（%d 帧）" % (out, len(rows)))
    return rows


def plot(path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit("没有安装 matplotlib。执行 pip install matplotlib 之后可以用 --plot 画图。")
    times, speed, distance, heading = [], [], [], []
    with open(path, encoding="utf-8") as f:
        for row in csv.DictReader(f):
            times.append(float(row["t_ms"]) / 1000)
            speed.append(float(row["v_mm_s"]))
            distance.append(float(row["range_mm"]) if row["quality"] == "good" else None)
            heading.append(float(row["heading_deg10"]) / 10)
    figure, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 8))
    axes[0].plot(times, speed)
    axes[0].set_ylabel("speed (mm/s)")
    axes[1].plot(times, distance)
    axes[1].set_ylabel("range (mm)")
    axes[2].plot(times, heading)
    axes[2].set_ylabel("heading (deg)")
    axes[2].set_xlabel("time (s)")
    image = path.rsplit(".", 1)[0] + ".png"
    figure.savefig(image)
    print("已写入 " + image)


def main():
    parser = argparse.ArgumentParser(description="记录小车的二进制遥测并保存成 CSV")
    parser.add_argument("--port", help="串口号，例如 COM3")
    parser.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    parser.add_argument("--out", default="telemetry.csv", help="输出的 CSV 文件")
    parser.add_argument("--seconds", type=float, help="记录时长，单位 s；省略时一直记录到按 Ctrl+C")
    parser.add_argument("--send", help="开始记录之前先发送一条调试命令，例如 start")
    parser.add_argument("--plot", action="store_true", help="记录之后把车速、距离和朝向画成图")
    parser.add_argument("--demo", action="store_true", help="不连接串口，用合成的数据检查解析是否正确")
    args = parser.parse_args()

    if args.demo:
        run_demo(args.out)
    elif not args.port:
        parser.error("需要用 --port 指定串口号（或者用 --demo）")
    else:
        record(args.port, args.baud, args.seconds, args.send, args.out)
    if args.plot:
        plot(args.out)


if __name__ == "__main__":
    main()
