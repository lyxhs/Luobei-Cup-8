#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""serial_link_check.py — 自动检查视觉串口链路（PC <-> 相机 / 板子）。

只依赖 Python 标准库，macOS / Linux 都能跑。

用法
----
    python3 serial_link_check.py                  # 自动找端口，115200，发 start 并等回帧
    python3 serial_link_check.py --port /dev/cu.usbserial-110
    python3 serial_link_check.py --scan           # 扫常见波特率，只看不主动发 start
    python3 serial_link_check.py --watch 30       # 只监听 30s（配合给相机断电再上电）
    python3 serial_link_check.py --loopback       # 自环测试：先把 TTL 的 TX/RX 短接

判读
----
    收到 AA 55 01 24 xx（xx 递增）      -> 相机心跳，链路通
    收到 AA 55 01 22 xx                -> 灯色帧，链路通
    收到 AA 55 01 23 xx                -> 路线帧，链路通
    收到 AA 55 01 21 01 D7             -> 正好是我们刚发的 start（自环/回显，接线接反）
    有字节但组不出帧                   -> 波特率/电平不对，或线上有噪声
    0 字节                             -> 适器 RX 没有电平变化：没接对/没共地/引脚没复用/相机没跑
"""

import argparse
import glob
import os
import sys
import termios
import time

START_FRAME = bytes([0xAA, 0x55, 0x01, 0x21, 0x01, 0xD7])
BAUDS = (115200, 230400, 57600, 38400, 19200, 9600)


# ---------------------------------------------------------------- 串口

def newest_port():
    """只认 USB 转串口适配器，绝不把 debug-console/蓝牙口当成目标。"""
    pats = ("/dev/cu.usbserial-*", "/dev/cu.wchusbserial*",
            "/dev/cu.SLAB_USBtoUART*", "/dev/tty.usbserial-*", "/dev/ttyUSB*")
    ports = []
    for pat in pats:
        ports.extend(glob.glob(pat))
    ports = [p for p in ports if "debug-console" not in p]
    return max(ports, key=lambda p: os.path.getmtime(p)) if ports else None


def open_raw(path, baud):
    speed = getattr(termios, "B%d" % baud, None)
    if speed is None:
        raise ValueError("termios 不支持 %d" % baud)
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    iflag, oflag, cflag, lflag, ispeed, ospeed, cc = a
    iflag = 0
    oflag = 0
    lflag = 0
    cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
    cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
    cc[termios.VMIN] = 0
    cc[termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW,
                      [iflag, oflag, cflag, lflag, speed, speed, cc])
    return fd


# ---------------------------------------------------------------- 协议

def crc8(body):
    crc = 0
    for b in body:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc


class Parser:
    MAX_DATA = 8

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        self.buf += chunk
        out = []
        while True:
            f = self._pop()
            if f is None:
                break
            out.append(f)
        return out

    def _pop(self):
        b = self.buf
        while len(b) >= 2 and not (b[0] == 0xAA and b[1] == 0x55):
            del b[0]
        if len(b) < 4:
            return None
        ln = b[2]
        if ln > self.MAX_DATA:
            del b[0]
            return None
        total = 5 + ln
        if len(b) < total:
            return None
        body = bytes(b[2:4 + ln])
        ok = crc8(body) == b[4 + ln]
        cmd = b[3]
        data = bytes(b[4:4 + ln])
        del b[:total]
        return (cmd, data, ok)


def classify(cmd, data):
    if cmd == 0x24:
        return "相机心跳 CMD=0x24 DATA=0x%02X" % (data[0] if data else 0)
    if cmd == 0x21:
        if len(data) >= 1 and data[0] == 0x01:
            return "start 回显（自环/回显，检查接线是否接反）"
        return "start 帧 CMD=0x21 DATA=0x%02X" % (data[0] if data else 0)
    if cmd == 0x22:
        return "灯色 CMD=0x22 DATA=0x%02X" % (data[0] if data else 0)
    if cmd == 0x23:
        return "路线 CMD=0x23 DATA=0x%02X" % (data[0] if data else 0)
    return "未知 CMD=0x%02X" % cmd


# ---------------------------------------------------------------- 测试

def listen(fd, dur, parser, tag):
    t0 = time.time()
    raw = 0
    frames = []
    while time.time() - t0 < dur:
        try:
            d = os.read(fd, 512)
        except BlockingIOError:
            d = b""
        except OSError as e:
            print("  [%s] 串口丢失：%s" % (tag, e))
            return raw, frames, False
        if d:
            raw += len(d)
            print("  [%s %6.3f] %s" % (tag, time.time() - t0, d.hex(" ").upper()))
            frames.extend(parser.feed(d))
        time.sleep(0.004)
    return raw, frames, True


def run_link(path, baud, after_s=8.0):
    print("== 打开 %s @ %d 8N1 ==" % (path, baud))
    try:
        fd = open_raw(path, baud)
    except Exception as e:
        print("打开失败：%s" % e)
        return 2

    parser = Parser()
    raw0, frames0, alive = listen(fd, 1.5, parser, "被动")
    if not alive:
        return 2
    print("  被动 1.5s：%d 字节，%d 帧" % (raw0, len(frames0)))

    print("== 模拟板子发 start：%s，200ms/帧，共 2.5s ==" % START_FRAME.hex(" ").upper())
    try:
        for _ in range(13):
            os.write(fd, START_FRAME)
            time.sleep(0.2)
    except OSError as e:
        print("写失败：%s" % e)

    raw1, frames1, alive = listen(fd, after_s, parser, "发送后")
    if not alive:
        return 2
    print("  发送后 %.1fs：%d 字节，%d 帧" % (after_s, raw1, len(frames1)))
    os.close(fd)

    frames = frames0 + frames1
    total_raw = raw0 + raw1
    good = [f for f in frames if f[2]]
    bad = [f for f in frames if not f[2]]

    print("\n== 结果 ==")
    print("  原始字节：%d" % total_raw)
    print("  有效帧：%d，CRC 错：%d" % (len(good), len(bad)))
    kinds = {}
    for cmd, data, ok in good:
        kinds[classify(cmd, data)] = kinds.get(classify(cmd, data), 0) + 1
    for k, v in sorted(kinds.items()):
        print("    %-45s x%d" % (k, v))

    print("\n== 判读 ==")
    if any(k.startswith(("相机心跳", "灯色", "路线")) for k in kinds):
        print("  链路通：相机在正常发帧。")
        return 0
    if any(k.startswith("start 回显") for k in kinds):
        print("  收到自己发的 start：TX/RX 短接或接成了自环，检查 TTL 与相机的交叉接线。")
        return 1
    if total_raw == 0:
        print("  0 字节：适配器 RX 上没有任何电平变化。按顺序查：")
        print("   1) TTL 的 RX 是否接到相机的 TX（A16 或 A19），TX 接相机 RX（A17 或 A18）")
        print("   2) GND 是否共地")
        print("   3) 接 A18/A19 时，跑的程序是否设过 pinmux（web_test.py 不设；main.py/listen_start 会设）")
        print("   4) 相机是否真的启动、程序是否在跑（看屏幕）")
        return 1
    print("  有字节但组不出帧：波特率不对（试 --scan）、电平不对或线上噪声。")
    return 1


def run_scan(path):
    print("== 扫描波特率（只看不主动发 start）==")
    any_hit = False
    for baud in BAUDS:
        try:
            fd = open_raw(path, baud)
        except Exception as e:
            print("%7d  打开失败 %s" % (baud, e))
            continue
        parser = Parser()
        raw, frames, alive = listen(fd, 1.5, parser, str(baud))
        os.close(fd)
        good = [f for f in frames if f[2]]
        print("%7d  %d 字节，%d 有效帧%s" % (baud, raw, len(good),
              "" if not good else "  -> " + ", ".join(classify(c, d) for c, d, _ in good[:3])))
        if good:
            any_hit = True
    if not any_hit:
        print("\n所有波特率都没有有效帧。")
    return 0 if any_hit else 1


def run_watch(path, dur):
    print("== 只监听 %.1fs：现在去给相机断电再上电 / 插拔线 ==" % dur)
    t0 = time.time()
    fd = None
    raw = 0
    parser = Parser()
    while time.time() - t0 < dur:
        if fd is None:
            try:
                fd = open_raw(path, 115200)
                print("[%6.2f] 打开 %s" % (time.time() - t0, path))
            except Exception:
                time.sleep(0.2)
                continue
        try:
            d = os.read(fd, 512)
        except BlockingIOError:
            d = b""
        except OSError as e:
            print("[%6.2f] 串口丢失（%s），等待重新插入" % (time.time() - t0, e))
            try:
                os.close(fd)
            except Exception:
                pass
            fd = None
            time.sleep(0.2)
            continue
        if d:
            raw += len(d)
            print("[%6.2f] %s" % (time.time() - t0, d.hex(" ").upper()))
            for cmd, data, ok in parser.feed(d):
                if ok:
                    print("         -> %s" % classify(cmd, data))
        time.sleep(0.004)
    if fd is not None:
        os.close(fd)
    print("总字节：%d" % raw)
    return 0 if raw else 1


def run_loopback(path):
    print("== 自环测试 ==")
    print("请先把 TTL 自己的 TX 和 RX 两根线短接（不要接相机），然后回车...")
    try:
        input()
    except EOFError:
        pass
    try:
        fd = open_raw(path, 115200)
    except Exception as e:
        print("打开失败：%s" % e)
        return 2
    msg = b"ZCodeLoopback123"
    os.write(fd, msg)
    time.sleep(0.3)
    got = b""
    try:
        while True:
            d = os.read(fd, 256)
            if not d:
                break
            got += d
    except BlockingIOError:
        pass
    os.close(fd)
    print("发：%s" % msg)
    print("收：%s" % got)
    if got == msg:
        print("PASS：适配器 + 驱动正常，问题在相机侧接线。")
        return 0
    print("FAIL：自环都收不到，先换适配器/驱动/USB 线。")
    return 1


def main():
    ap = argparse.ArgumentParser(description="视觉串口链路自动检查")
    ap.add_argument("--port", help="串口设备，默认自动选最新的 usbserial")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--scan", action="store_true", help="扫常见波特率")
    ap.add_argument("--watch", type=float, metavar="SEC", help="只监听这么多秒")
    ap.add_argument("--loopback", action="store_true", help="TX/RX 短接自环测试")
    ap.add_argument("--after", type=float, default=8.0, help="发 start 后监听多少秒")
    args = ap.parse_args()

    path = args.port or newest_port()
    if not path:
        print("没有找到串口设备（/dev/cu.usbserial-*）")
        return 2
    print("端口：%s" % path)

    if args.loopback:
        return run_loopback(path)
    if args.scan:
        return run_scan(path)
    if args.watch is not None:
        return run_watch(path, args.watch)
    return run_link(path, args.baud, args.after)


if __name__ == "__main__":
    sys.exit(main())