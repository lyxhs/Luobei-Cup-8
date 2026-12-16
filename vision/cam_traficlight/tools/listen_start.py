#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""listen_start.py — 守候电控的 start 帧，收到就把红绿灯程序拉起来。

背景
----
相机上先后要跑两个程序：

  1) 号码牌识别（web_test.py）—— 开机就跑，一直跑到电控说"准备发车"
  2) 红绿灯识别（main.py）    —— 只在电控发出 start 帧之后才需要

两个程序都要独占相机（MaixCAM 同一时刻只允许一个进程开 camera），
所以只能"停一个、再起一个"，不能同时存在。

为什么单独一个脚本，不写进 main.py
-----------------------------------
main.py 是红绿灯程序本身，它得先被启动，里面的代码才会执行。
而这里要做的事是"它还没启动的时候，等信号把它拉起来"——
这件事发生在 main.py 之外，所以只能独立成一个守护脚本。

为什么串口读放在这个脚本里
--------------------------
相机只有一路 /dev/ttyS1，同一时刻只能有一个进程 read，否则字节会被抢走。
号码牌程序（web_test.py）只写不读，main.py 也只写不读，
所以这里独占读端是安全的；它俩写出去的帧不受影响。

帧格式（与电控 bsp/bsp_vision_uart.c 一致）
------------------------------------------
    AA 55 | LEN | CMD | DATA... | CRC8
    CRC8：多项式 0x07、初值 0x00，只算 LEN + CMD + DATA（不含帧头）
    start 帧固定为：AA 55 01 21 01 D7

用法
----
    python3 listen_start.py              # 常驻（开机由 init 脚本拉起）
    python3 listen_start.py --watch-log  # 监视数字牌日志，看到发送 01/02/03 后延迟切换
    python3 listen_start.py --dry-run    # 只打印，不切换程序
    python3 listen_start.py --once       # 切过去后就退出，不负责重启
    python3 listen_start.py --simulate   # 不碰硬件，喂几帧验证解析逻辑

环境变量（一般不用改）
----------------------
    UART_DEV       默认 /dev/ttyS1
    UART_BAUD      默认 115200
    DIGIT_PATTERN  号码牌程序的进程特征，默认 web_test.py
    MAIN_SCRIPT    红绿灯程序路径，不填则自动查找
    MAIN_PATTERN   红绿灯程序的进程特征，不填则用文件名
    DIGIT_LOG      数字 demo 日志，默认 /tmp/demo.log（--watch-log 用）
    SWITCH_DELAY_S 看到数字发送后等多久再切，默认 30 秒
"""

import argparse
import glob
import os
import signal
import subprocess
import time

# ---------------------------------------------------------------- 配置

UART_DEV = os.environ.get("UART_DEV", "/dev/ttyS1")
UART_BAUD = int(os.environ.get("UART_BAUD", "115200"))

# 串口设备 -> (TX 引脚, TX 功能, RX 引脚, RX 功能)
# MaixCAM：ttyS0 = UART0（A16/A17，系统默认日志口），ttyS1 = UART1（A19/A18）
UART_PINMAP = {
    "/dev/ttyS1": ("A19", "UART1_TX", "A18", "UART1_RX"),
    "/dev/ttyS0": ("A16", "UART0_TX", "A17", "UART0_RX"),
}

def _build_baud_const():
    """把 115200 这类数字映射成 termios.B115200，缺哪个就跳过哪个。"""
    try:
        import termios
    except Exception:
        return {}
    table = {}
    for rate in (9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600):
        name = "B{}".format(rate)
        if hasattr(termios, name):
            table[rate] = getattr(termios, name)
    return table

BAUD_CONST = _build_baud_const()

DIGIT_PATTERN = os.environ.get("DIGIT_PATTERN", "web_test.py")

# 路径和进程名都不写死，启动时按候选列表找（见 pick_main_script）
_MAIN_ENV = os.environ.get("MAIN_SCRIPT", "").strip()
_MAIN_PATTERN_ENV = os.environ.get("MAIN_PATTERN", "").strip()
_HERE = os.path.dirname(os.path.abspath(__file__))
MAIN_SCRIPT = ""
MAIN_PATTERN = ""

TRIGGER_CMD = 0x21        # 板子 -> 视觉：开始识别
TRIGGER_DATA = 0x01       # DATA=0x01 表示"开始"

NEED_FRAMES = 2           # 连续几帧才认（电控 200ms 一帧，两帧约 400ms）
FRAME_WINDOW_MS = 1500    # 两帧之间超过这个时间就重新计数
CAMERA_RELEASE_MS = 1200  # 杀掉旧程序后，等它把相机和 VI 缓冲释放掉
MAX_RESTART = 5           # main.py 崩了最多重起几次
RESTART_DELAY = 2.0       # 每次重起的间隔

DIGIT_LOG = os.environ.get("DIGIT_LOG", "/tmp/demo.log")
SWITCH_DELAY_S = float(os.environ.get("SWITCH_DELAY_S", "30"))  # 看到数字发送后等多久再切

# ---------------------------------------------------------------- 工具

def now_str():
    return time.strftime("%H:%M:%S")

def log(msg):
    print("[{}] {}".format(now_str(), msg), flush=True)

def pick_main_script():
    """找红绿灯程序，返回 (路径, 进程特征)。"""
    cands = []
    if _MAIN_ENV:
        cands.append(_MAIN_ENV)
    cands += [
        "/root/mine_main.py",
        "/root/main.py",
        os.path.join(_HERE, "main.py"),
    ]
    cands += sorted(glob.glob("/root/detector_traficlight/*/main.py"))
    cands += sorted(glob.glob("/root/light*/main.py"))
    for path in cands:
        if path and os.path.isfile(path):
            if _MAIN_ENV and path != _MAIN_ENV:
                log("MAIN_SCRIPT={} 不存在，改用 {}".format(_MAIN_ENV, path))
            return path, (_MAIN_PATTERN_ENV or os.path.basename(path))
    return (_MAIN_ENV or "/root/mine_main.py"), (_MAIN_PATTERN_ENV or "mine_main.py")

MAIN_SCRIPT, MAIN_PATTERN = pick_main_script()

def crc8(body):
    """CRC8：多项式 0x07、初值 0x00。与固件视同一份算法。"""
    crc = 0
    for b in body:
        crc ^= b & 0xFF
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
    return crc

def parse_route_tx(line):
    """解析数字 demo 日志里的 TX 行，是 01/02/03 路线帧就返回数字，否则 None。"""
    if isinstance(line, bytes):
        line = line.decode("utf-8", "ignore")
    line = line.strip()
    if not line.startswith("TX "):
        return None
    try:
        raw = bytes.fromhex(line[3:].strip())
    except ValueError:
        return None
    if len(raw) != 6 or raw[:4] != b"\xAA\x55\x01\x23":
        return None
    if crc8(raw[2:5]) != raw[5]:
        return None
    if raw[4] in (1, 2, 3):
        return raw[4]
    return None

def watch_digit_log():
    """盯 /tmp/demo.log，数字 demo 把 1/2/3 发出去就返回那个数字。

    日志会被 startdemo.sh 用 > 重定向重写，所以这里同时看 inode 和文件大小：
    inode 换了（重建）或文件变短了（截断）都从头开始读。
    启动时已存在的旧内容跳过，避免把上一次运行的数字当成新事件。
    """
    existed = os.path.exists(DIGIT_LOG)
    offset = None
    ino = None
    buf = b""
    while True:
        try:
            st = os.stat(DIGIT_LOG)
        except OSError:
            time.sleep(0.2)
            continue
        if offset is None:
            offset = st.st_size if existed else 0
            ino = st.st_ino
            log("监视 {}（从 {} 字节开始）".format(DIGIT_LOG, offset))
        if st.st_ino != ino:
            ino = st.st_ino
            offset = 0
            buf = b""
        if st.st_size < offset:
            offset = 0
            buf = b""
        if st.st_size > offset:
            try:
                with open(DIGIT_LOG, "rb") as f:
                    f.seek(offset)
                    chunk = f.read()
            except OSError:
                time.sleep(0.2)
                continue
            offset += len(chunk)
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                code = parse_route_tx(line)
                if code is not None:
                    log("数字 demo 已发送数字 {}".format(code))
                    return code
        time.sleep(0.2)

def proc_cmdline(pid):
    """读 /proc/<pid>/cmdline 拿到完整命令行（比 ps 可靠，ps 会截断）。"""
    try:
        with open("/proc/{}/cmdline".format(pid), "rb") as f:
            raw = f.read()
    except Exception:
        return ""
    return raw.replace(b"\x00", b" ").decode("utf-8", "ignore").strip()

def find_pids(pattern):
    """按命令行子串找进程号，跳过自己和守候脚本本身。

    设备上 busybox 既没有 pkill 也没有 pgrep，所以直接扫 /proc，
    找到之后用 os.kill 发信号，不依赖任何外部命令。
    """
    me = os.getpid()
    found = []
    try:
        entries = os.listdir("/proc")
    except Exception:
        return found
    for entry in entries:
        if not entry.isdigit():
            continue
        pid = int(entry)
        if pid == me:
            continue
        cmd = proc_cmdline(pid)
        if not cmd or "listen_start" in cmd:
            continue
        if pattern in cmd:
            found.append(pid)
    return found

def proc_running(pattern):
    return bool(find_pids(pattern))

def setup_pinmux(dev):
    """把串口引脚切到复用功能。

    MaixCAM 出厂时 A19/A18 是普通 GPIO，不是 UART1；
    光开 /dev/ttyS1 不会自动改引脚复用，内核照样收不到字节。
    这一点在"冷启动、还没有任何 MaixPy 程序跑过"时尤其致命——
    如果之前 main.py 或 web_test.py 已经设过，引脚会一直保持串口状态，
    所以这个 bug 表现为"有时候灵、重启就废"。
    """
    entry = UART_PINMAP.get(dev)
    if entry is None:
        log("未知串口 {}，跳过引脚复用设置".format(dev))
        return False
    try:
        from maix import pinmap
    except Exception as exc:
        log("导入 maix.pinmap 失败（{}），引脚可能还是 GPIO".format(exc))
        return False
    try:
        pinmap.set_pin_function(entry[0], entry[1])
        pinmap.set_pin_function(entry[2], entry[3])
        log("引脚复用已设置：{}={}, {}={}".format(entry[0], entry[1], entry[2], entry[3]))
        return True
    except Exception as exc:
        log("设置引脚复用失败：{}".format(exc))
        return False

def setup_raw(fd):
    """把串口设成 raw 模式 + 明确波特率。

    raw 这一步不能省：串口设备默认是"终端规范模式"（canonical），
    内核会按行缓冲、还会做 CR/LF 转换、吃掉 0x03/0x11/0x13 这类控制字节。
    我们的帧是二进制、没有换行，不设 raw 的话根本等不到数据。

    波特率也必须显式设：Linux 串口打开时的默认速度来自驱动，常见是 9600，
    不是我们约定的 115200。不设就等于用错速率，收到一堆乱码或干脆没有。
    """
    try:
        import termios
        speed = BAUD_CONST.get(UART_BAUD)
        if speed is None:
            log("警告：不支持的波特率 {}，用驱动默认".format(UART_BAUD))
        attrs = termios.tcgetattr(fd)
        # 关掉：ICRNL（CR->LF）、IXON/IXOFF（软件流控）、ECHO、ICANON（行缓冲）
        attrs[0] &= ~(termios.ICRNL | termios.IXON | termios.IXOFF | termios.INLCR)
        attrs[1] &= ~termios.OPOST
        attrs[3] &= ~(termios.ICANON | termios.ECHO | termios.ECHOE | termios.ISIG)
        if speed is not None:
            attrs[4] = speed          # ispeed
            attrs[5] = speed          # ospeed
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        return True
    except Exception as exc:      # 没有 termios 也不致命，只是可能收不到
        log("设置 raw 模式失败（{}），继续".format(exc))
        return False

# ---------------------------------------------------------------- 帧解析

class FrameParser:
    """逐字节状态机：从串口流里切出 AA 55 LEN CMD DATA CRC8。

    串口是字节流，一帧可能被拆成几次 read 才到齐，也可能一次到好几帧，
    所以必须自己攒缓冲，不能假设 read() 一次就是一帧。
    """

    MAX_DATA = 8      # 和固件 VIS_MAX_DATA 保持一致，超了当非法帧

    def __init__(self):
        self.buf = bytearray()

    def feed(self, chunk):
        """喂一段字节，返回这次能解析出来的所有帧 [(cmd, data, crc_ok), ...]。"""
        self.buf += chunk
        frames = []
        while True:
            f = self._pop()
            if f is None:
                break
            frames.append(f)
        return frames

    def _pop(self):
        b = self.buf
        # 1) 对齐到帧头：丢掉不是 AA 55 开头的字节
        while len(b) >= 2 and not (b[0] == 0xAA and b[1] == 0x55):
            del b[0]
        if len(b) < 4:
            return None
        # 2) LEN 越界直接丢一个字节，重新找帧头
        ln = b[2]
        if ln > self.MAX_DATA:
            del b[0]
            return None
        # 帧布局：AA 55 | LEN | CMD | DATA(ln 个) | CRC
        total = 2 + 1 + 1 + ln + 1
        if len(b) < total:
            return None                 # 还没收齐
        body = bytes(b[2:4 + ln])       # LEN + CMD + DATA
        crc = b[4 + ln]
        cmd = b[3]
        data = bytes(b[4:4 + ln])
        ok = (crc8(body) == crc)
        del b[:total]
        return (cmd, data, ok)

# ---------------------------------------------------------------- 动作

def stop_digit(dry):
    """停掉号码牌程序，把相机让出来。

    只用 SIGTERM，不用 SIGKILL：-9 会让它来不及释放相机和 VI 缓冲，
    下一次启动就会撞上「No buffer space available」然后 SIGSEGV。
    """
    pids = find_pids(DIGIT_PATTERN)
    if not pids:
        log("号码牌程序没在跑，跳过停止")
        return True

    log("停止号码牌程序（{}，pid {}）".format(DIGIT_PATTERN, pids))
    if dry:
        return True

    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except Exception as exc:
            log("向 {} 发 SIGTERM 失败：{}".format(pid, exc))

    # 等它自己退出，最多 10 秒
    for _ in range(100):
        if not proc_running(DIGIT_PATTERN):
            log("号码牌程序已退出")
            time.sleep(CAMERA_RELEASE_MS / 1000.0)
            return True
        time.sleep(0.1)
    log("警告：号码牌程序 10 秒还没退出，继续尝试启动红绿灯")
    return False

def stop_digit_watchdogs(dry):
    """停掉数字 demo 的看门狗/启动脚本，免得切换后又把 demo 拉起来。"""
    for pattern in ("watchdemo.sh", "startdemo.sh"):
        pids = find_pids(pattern)
        if not pids:
            continue
        log("停止 {}（pid {}）".format(pattern, pids))
        if dry:
            continue
        for pid in pids:
            try:
                os.kill(pid, signal.SIGTERM)
            except Exception as exc:
                log("停 {} 失败：{}".format(pid, exc))
    for _ in range(50):
        if not (proc_running("watchdemo.sh") or proc_running("startdemo.sh")):
            break
        time.sleep(0.1)

def start_main(dry):
    """后台起红绿灯程序，日志追加到 /tmp/mine.log。"""
    global MAIN_SCRIPT, MAIN_PATTERN
    if proc_running(MAIN_PATTERN):
        log("红绿灯程序已经在跑，不重复启动")
        return True
    if not os.path.exists(MAIN_SCRIPT):
        MAIN_SCRIPT, MAIN_PATTERN = pick_main_script()   # 程序可能是后传上来的
    if not os.path.exists(MAIN_SCRIPT):
        log("启动失败：找不到 {}".format(MAIN_SCRIPT))
        return False

    cmd = "nohup python3 -u {} >> /tmp/mine.log 2>&1 &".format(MAIN_SCRIPT)
    log("启动红绿灯程序：{}".format(MAIN_SCRIPT))
    if dry:
        return True

    subprocess.Popen(["sh", "-c", cmd])
    time.sleep(2.0)                     # 给模型加载留点时间
    if proc_running(MAIN_PATTERN):
        log("红绿灯程序已启动")
        return True
    log("启动失败：进程没起来，看 /tmp/mine.log")
    return False

def monitor_main(dry):
    """切过去之后负责看门：崩了重起，最多 MAX_RESTART 次。"""
    restarts = 0
    while True:
        time.sleep(2.0)
        if proc_running(MAIN_PATTERN):
            continue
        restarts += 1
        if restarts > MAX_RESTART:
            log("红绿灯程序连挂 {} 次，放弃".format(MAX_RESTART))
            return
        log("红绿灯程序不在了，第 {} 次重起".format(restarts))
        if not dry:
            start_main(dry)
        time.sleep(RESTART_DELAY)

# ---------------------------------------------------------------- 主流程

def switch_to_main(dry):
    ok = stop_digit(dry)
    if not ok and not dry:
        log("旧程序没停干净，仍然尝试启动（大概率会因相机占用失败）")
    return start_main(dry)

def run_watch_log(args):
    """看数字 demo 的日志：它把 01/02/03 发出去后，等 SWITCH_DELAY_S 秒再切红绿灯。"""
    log("监视数字牌发送日志：{}".format(DIGIT_LOG))
    log("红绿灯程序：{}".format(MAIN_SCRIPT))
    log("切换延迟：{} 秒".format(SWITCH_DELAY_S))
    code = watch_digit_log()
    log("看到数字 {}，{} 秒后切换".format(code, SWITCH_DELAY_S))
    if SWITCH_DELAY_S > 0:
        time.sleep(SWITCH_DELAY_S)
    stop_digit_watchdogs(args.dry_run)
    switch_to_main(args.dry_run)
    if args.once:
        log("--once：切换完成，退出")
        return
    monitor_main(args.dry_run)

def run_real(args):
    """真机常驻：开串口、等 start 帧、切换。"""
    parser = FrameParser()
    hits = 0
    last_hit_ms = 0
    switched = False

    log("等待串口 {} ...".format(UART_DEV))
    log("红绿灯程序：{}".format(MAIN_SCRIPT))
    setup_pinmux(UART_DEV)          # 先把 A19/A18 从 GPIO 切到 UART1，否则收不到任何字节
    fd = -1
    while fd < 0:
        try:
            fd = os.open(UART_DEV, os.O_RDONLY | os.O_NONBLOCK)
            setup_raw(fd)
            log("串口已打开：{}，{} 8N1".format(UART_DEV, UART_BAUD))
        except Exception as exc:
            log("打开失败（{}），2 秒后重试".format(exc))
            time.sleep(2.0)

    log("守候 start 帧：AA 55 01 21 01 D7")
    while True:
        try:
            data = os.read(fd, 64)
        except BlockingIOError:
            data = b""
        except OSError as exc:
            log("读串口出错：{}，重开".format(exc))
            try:
                os.close(fd)
            except Exception:
                pass
            time.sleep(1.0)
            try:
                fd = os.open(UART_DEV, os.O_RDONLY | os.O_NONBLOCK)
            except Exception:
                time.sleep(1.0)
            continue

        if not data:
            time.sleep(0.02)
            continue

        for cmd, payload, ok in parser.feed(data):
            if not ok:
                continue
            if cmd == TRIGGER_CMD and len(payload) >= 1 and payload[0] == TRIGGER_DATA:
                now_ms = int(time.time() * 1000)
                if now_ms - last_hit_ms > FRAME_WINDOW_MS:
                    hits = 0
                hits += 1
                last_hit_ms = now_ms
                log("收到 start 帧（第 {} 次）".format(hits))
                if hits >= NEED_FRAMES and not switched:
                    switched = True
                    log("连续 {} 帧确认，开始切换".format(hits))
                    switch_to_main(args.dry_run)
                    if args.once:
                        log("--once：切换完成，退出")
                        return
                    monitor_main(args.dry_run)

def run_simulate():
    """离线自测：不碰硬件，喂几种帧看解析对不对。"""
    p = FrameParser()

    def make(cmd, data):
        body = bytes([len(data), cmd]) + bytes(data)
        return b"\xAA\x55" + body + bytes([crc8(body)])

    cases = [
        ("正确的 start 帧", make(0x21, [0x01])),
        ("start 帧但 DATA=0", make(0x21, [0x00])),
        ("灯色帧 0x22", make(0x22, [0x02])),
        ("CRC 错的 start 帧", b"\xAA\x55\x01\x21\x01\x00"),
        ("前面有垃圾字节", b"\x00\xFF" + make(0x21, [0x01])),
        ("被拆成两半", make(0x21, [0x01])[:3]),
    ]
    for name, raw in cases:
        got = p.feed(raw)
        print("{:24s} {} -> {}".format(name, raw.hex(" ").upper(), got))

    # 拆成两半的再补一次
    got = p.feed(make(0x21, [0x01])[3:])
    print("{:24s} 补全后半帧 -> {}".format("", got))

def main():
    ap = argparse.ArgumentParser(description="等电控 start 帧，收到就启动红绿灯程序")
    ap.add_argument("--watch-log", action="store_true",
                    help="监视数字 demo 日志，看到发送 01/02/03 后延迟切换")
    ap.add_argument("--dry-run", action="store_true", help="只打印，不真的杀进程/起程序")
    ap.add_argument("--once", action="store_true", help="切换完成后退出，不做看门")
    ap.add_argument("--simulate", action="store_true", help="离线自测帧解析，不碰硬件")
    args = ap.parse_args()

    if args.simulate:
        run_simulate()
        return

    try:
        if args.watch_log:
            run_watch_log(args)
        else:
            run_real(args)
    except KeyboardInterrupt:
        log("收到 Ctrl-C，退出")

if __name__ == "__main__":
    main()
