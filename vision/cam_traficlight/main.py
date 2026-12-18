# 红绿灯识别：YOLO 找灯牌，再对框内做 HSV 判色，结果经串口发给主控。
# 串口协议跟电控 bsp/bsp_vision_uart.c 对齐：AA 55 LEN CMD DATA CRC8（6 字节）
# 灯色 00 灭 / 01 红 / 02 绿 / 03 黄，250ms 发一帧（4Hz），没目标也要照发 00。
# 检测框另外用 comm 协议投给 MaixVision，方便在电脑上看效果。

from maix import camera, display, image, nn, app, comm, _maix

import struct
import os
import signal
import sys
import time as pytime

# SIGTERM 也按 MaixPy 自带的方式安全退出：
# MaixPy 默认接管 SIGINT/SIGILL/SIGABRT，不接管 SIGTERM。
# MaixCAM 必须在这里调用 do_exit_function() 释放多媒体资源，
# 否则可能卡在 vpss_stop_grp（D 状态）。
def _on_sigterm(signum, frame):
    print("收到 SIGTERM，准备退出", flush=True)
    app.set_exit_flag(True)
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    _maix.util.do_exit_function()
    sys.exit(0)

signal.signal(signal.SIGTERM, _on_sigterm)

# 模型优先用脚本同目录那份，整个文件夹拷到哪都能跑，没有才退回设备目录
_HERE = os.path.dirname(os.path.abspath(__file__))
model_path = os.path.join(_HERE, "model_333606.mud")
if not os.path.exists(model_path):
    model_path = "/root/models/maixhub/333606/model_333606.mud"

CONF_TH = 0.5      # 置信度阈值
IOU_TH = 0.45      # NMS

report_on = True
APP_CMD_DETECT_RES = 0x02

ENABLE_COLOR_JUDGE = True
ENABLE_UART = True
UART_DEV = "/dev/ttyS1"      # ttyS0 被 MaixVision 占了，别用
UART_BAUD = 115200
SEND_INTERVAL_MS = 250       # 4Hz（原 2Hz/500ms，按电控要求翻倍）
HEARTBEAT_MS = 200           # 心跳 5Hz：跟目标、判色都无关，只证明程序还活着
OFF_HOLD_MS = 300            # 丢目标后保持一会儿再报灭，防单帧漏检闪一下

# 屏幕开关：默认关。运行中 touch /root/display_on 开屏，rm /root/display_on 关屏
DISPLAY_FLAG = os.environ.get("DISPLAY_FLAG", "/root/display_on")

SNAP_FLAG = "/tmp/snap.flag"  # touch 一下就存一张当前画面
SNAP_PATH = "/tmp/snap.jpg"

class ColorJudge:
    def __init__(self):
        self.enable = True
        self.v_highlight = 230    # 亮过这个算过曝
        self.s_min = 70           # 饱和度太低算灰白
        self.grid = 12            # 判色只在小图上做：12x12=144 个采样点
        self.min_valid = 10       # 有效采样点太少不判

        # H 用 OpenCV 的 0~180，红色跨 0 点所以分两段
        self.h_red = [(0, 10), (170, 180)]
        self.h_yellow = (20, 38)
        self.h_green = (45, 95)

        self.w_red = 1.4          # 红绿过曝被稀释，给点权重补偿
        self.w_green = 1.3
        self.w_yellow = 1.0
        self.min_ratio = 0.25
        self.debug = False

    @staticmethod
    def crop(img, x, y, w, h):
        try:
            return img.crop(x, y, w, h)
        except Exception:
            pass
        try:
            return img.crop((x, y, w, h))
        except Exception:
            pass
        raise RuntimeError("crop 调用失败")

    def judge(self, img, box):
        """判灯色：返回 "red"/"yellow"/"green"，判不出来给 None。

        做法：先把检测框缩到 grid x grid 的小图，再逐像素算色相投票。
        - 判色只需要颜色比例，12x12=144 个采样点足够，比在原图上跑快一个数量级
        - 过曝高光（V 太高）和灰白背景（S 太低）照旧剔除，语义和老算法一致
        """
        if not self.enable:
            return None
        try:
            roi = self.crop(img, box.x, box.y, box.w, box.h)
            roi = roi.resize(self.grid, self.grid)
            data = roi.to_bytes()
        except Exception as e:
            if self.debug:
                print("[颜色] 取像素失败:", e)
            return None

        n_valid = 0
        n_red = 0
        n_yellow = 0
        n_green = 0

        for i in range(0, len(data), 3):
            r = data[i]
            g = data[i + 1]
            b = data[i + 2]

            # 三通道最大/最小，手写比较比 max()/min() 快不少
            if r >= g:
                if r >= b:
                    mx, mn = r, (g if g < b else b)
                else:
                    mx, mn = b, (r if r < g else g)
            else:
                if g >= b:
                    mx, mn = g, (b if b < r else r)
                else:
                    mx, mn = b, (r if r < g else g)

            if mx > self.v_highlight or mx == 0:
                continue                      # 过曝高光，不参与统计
            d = mx - mn
            if d * 255 < self.s_min * mx:
                continue                      # 灰白背景，不参与统计
            n_valid += 1

            # 色相 0~180
            if mx == r:
                h = 30.0 * ((g - b) / d % 6.0)
            elif mx == g:
                h = 30.0 * ((b - r) / d + 2.0)
            else:
                h = 30.0 * ((r - g) / d + 4.0)
            if h < 0.0:
                h += 180.0

            if (self.h_red[0][0] <= h <= self.h_red[0][1]) or \
                    (self.h_red[1][0] <= h <= self.h_red[1][1]):
                n_red += 1
            elif self.h_yellow[0] <= h <= self.h_yellow[1]:
                n_yellow += 1
            elif self.h_green[0] <= h <= self.h_green[1]:
                n_green += 1

        if n_valid < self.min_valid:
            if self.debug:
                print(f"[颜色] 有效采样点太少: {n_valid}")
            return None

        if self.debug:
            print(f"[颜色] valid={n_valid} red={n_red} "
                  f"yellow={n_yellow} green={n_green}")

        scores = {
            "red": n_red * self.w_red,
            "yellow": n_yellow * self.w_yellow,
            "green": n_green * self.w_green,
        }
        best = max(scores, key=scores.get)
        if scores[best] <= 0:
            return None

        raw = {"red": n_red, "yellow": n_yellow, "green": n_green}
        if raw[best] / float(n_valid) < self.min_ratio:
            return None
        return best

class MainUart:
    # 帧：AA 55 LEN CMD DATA... CRC8，LEN 是 DATA 字节数
    # 灯色和心跳都是 1 字节数据，所以固定 6 字节，例如灭：AA 55 01 22 00 EF
    # CMD 0x21 = 电控发来的 start（板子->视觉），0x22 = 灯色，0x23 = 路线
    # 心跳用 0x24，避免和 0x21 的 start 帧混在一起（首帧序号也是 01，会完全撞上）
    # 视觉在线由每 250ms 一帧的 0x22 灯色帧维持（固件 1500ms 无帧才判掉线）
    # 类别得按名字查表：333606 是 green=0/red=1/yellow=2，跟协议对不上
    # 另外绿灯是 02、黄灯是 03，老版是黄 02 绿 03，改协议最容易在这翻车

    CMD_HEARTBEAT = 0x24     # 心跳：DATA 是递增序号（不要用 0x21，那是电控的 start 命令字）
    CMD_LIGHT = 0x22
    CMD_ROUTE = 0x23
    CODE = {"red": 0x01, "green": 0x02, "yellow": 0x03}
    OFF = 0x00

    @staticmethod
    def crc8(body):
        """CRC8：多项式 0x07、初值 0x00，覆盖 LEN + CMD + DATA。"""
        crc = 0
        for b in body:
            crc ^= b & 0xFF
            for _ in range(8):
                crc = ((crc << 1) ^ 0x07) & 0xFF if (crc & 0x80) else (crc << 1) & 0xFF
        return crc

    @classmethod
    def build_frame(cls, cmd, code):
        body = [0x01, cmd & 0xFF, code & 0xFF]      # LEN=1、CMD、DATA
        return bytes([0xAA, 0x55] + body + [cls.crc8(body)])

    def __init__(self, dev=UART_DEV, baud=UART_BAUD, enable=ENABLE_UART):
        self.enable = enable
        self.dev = dev
        self.ser = None
        self._last_tx_ms = 0
        self._tx_error = False

        if not self.enable:
            print("[串口] 已关闭（ENABLE_UART = False）")
            return

        # ttyS1 的 A19/A18 出厂不是串口功能，不设 pinmap 的话
        # 串口能打开、write 也返回成功，但数据根本到不了引脚
        _pinmap = {
            "/dev/ttyS0": ("A16", "UART0_TX", "A17", "UART0_RX"),
            "/dev/ttyS1": ("A19", "UART1_TX", "A18", "UART1_RX"),
        }.get(dev)
        if _pinmap is not None:
            try:
                from maix import pinmap
                pinmap.set_pin_function(_pinmap[0], _pinmap[1])
                pinmap.set_pin_function(_pinmap[2], _pinmap[3])
                print(f"[串口] 引脚 {_pinmap[0]}={_pinmap[1]}, {_pinmap[2]}={_pinmap[3]}")
            except Exception as e:
                print("[串口] 引脚映射失败:", e)

        try:
            from maix import uart
            self.ser = uart.UART(dev, baud)
            print(f"[串口] {dev} @ {baud} 已打开")
        except Exception as e:
            print(f"[串口] 打开 {dev} 失败: {e}")
            print("[串口] 颜色不会发给主控，但程序继续运行")

    def send_code(self, code):
        if not self.enable or self.ser is None:
            return
        now_ms = int(pytime.time() * 1000)
        if now_ms - self._last_tx_ms < SEND_INTERVAL_MS:
            return
        self._last_tx_ms = now_ms
        frame = self.build_frame(self.CMD_LIGHT, code)
        try:
            self.ser.write(frame)
            self._tx_error = False
        except Exception as e:
            if not self._tx_error:      # 只报第一次，免得刷屏
                print("[串口] 发送失败:", e)
                self._tx_error = True

    def send_color(self, color):
        code = self.CODE.get(color)
        if code is None:
            return False
        self.send_code(code)
        return True

    def send_heartbeat(self, seq):
        """心跳帧：AA 55 01 24 <序号> <CRC>。

        单独发、无条件发，是因为它要回答的问题跟灯色无关：
        「视觉程序还在跑吗」。判色关了、镜头前没灯、YOLO 这一帧卡了一下，
        心跳都得照走，否则主控会当成视觉掉线。
        """
        if not self.enable or self.ser is None:
            return
        try:
            self.ser.write(self.build_frame(self.CMD_HEARTBEAT, seq & 0xFF))
            self._tx_error = False
        except Exception as e:
            if not self._tx_error:
                print("[串口] 心跳发送失败:", e)
                self._tx_error = True
detector = nn.YOLOv5(model=model_path)
cam = camera.Camera(detector.input_width(),
                    detector.input_height(),
                    detector.input_format())
dis = None                   # 屏幕按 /root/display_on 按需开启
_disp_err = False
p = comm.CommProtocol(buff_size=1024)

color_judge = ColorJudge()
color_judge.enable = ENABLE_COLOR_JUDGE
main_uart = MainUart()

print(f"[启动] 模型输入 {detector.input_width()}x{detector.input_height()}，"
      f"类别 {detector.labels}")
print(f"[启动] 颜色判断={'开' if ENABLE_COLOR_JUDGE else '关'}")
print(f"[显示] 屏幕初始状态={'开' if os.path.exists(DISPLAY_FLAG) else '关'}（开关文件 {DISPLAY_FLAG}）")

def encode_objs(objs):
    # 2B x, 2B y, 2B w, 2B h, 2B class, 4B score，发给 MaixVision
    body = b''
    for obj in objs:
        body += struct.pack("<hhHHHf",
                            obj.x, obj.y, obj.w, obj.h,
                            obj.class_id, obj.score)
    return body

_last_seen_ms = 0             # 上一次判出颜色的时刻
_send_code = MainUart.OFF     # 当前要发的码
_frame_cnt = 0
_last_hb_ms = 0               # 上一次发心跳的时刻
_hb_seq = 0                   # 心跳序号，0~255 循环

while not app.need_exit():
    img = cam.read()
    now_ms = int(pytime.time() * 1000)

    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    if len(objs) > 0 and report_on:
        body = encode_objs(objs)
        p.report(APP_CMD_DETECT_RES, body)

    best_color = None
    for obj in objs:
        img.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_RED)
        yolo_label = f'{detector.labels[obj.class_id]}: {obj.score:.2f}'
        img.draw_string(obj.x, obj.y, yolo_label,
                        color=image.COLOR_RED, scale=1.0)

        if ENABLE_COLOR_JUDGE:
            color = color_judge.judge(img, obj)
            if color is not None:
                img.draw_string(obj.x, obj.y + 18, f"-> {color}",
                                color=image.COLOR_GREEN, scale=1.0)
                if best_color is None or obj.score > best_color[1]:
                    best_color = (color, obj.score)

    # 心跳：不管有没有目标、判色开没开，每 200ms 一帧
    if ENABLE_UART and now_ms - _last_hb_ms >= HEARTBEAT_MS:
        _last_hb_ms = now_ms
        _hb_seq = (_hb_seq + 1) & 0xFF
        main_uart.send_heartbeat(_hb_seq)

    # 判出颜色就发；丢了目标先撑一会儿，超过 OFF_HOLD_MS 再报灭
    if ENABLE_UART and ENABLE_COLOR_JUDGE:
        if best_color is not None:
            _last_seen_ms = now_ms
            _send_code = MainUart.CODE[best_color[0]]
        elif now_ms - _last_seen_ms > OFF_HOLD_MS:
            _send_code = MainUart.OFF
        main_uart.send_code(_send_code)

    # 屏幕开关：存在 DISPLAY_FLAG 就开屏，否则关屏；运行中可随时切换
    want_disp = os.path.exists(DISPLAY_FLAG)
    if want_disp:
        if dis is None and not _disp_err:
            try:
                dis = display.Display()
                print("[显示] 屏幕已开启", flush=True)
            except Exception as e:
                print("[显示] 开启失败:", e, flush=True)
                _disp_err = True
    else:
        _disp_err = False
        if dis is not None:
            try:
                dis.close()
            except Exception as e:
                print("[显示] 关闭异常:", e, flush=True)
            dis = None
            print("[显示] 屏幕已关闭", flush=True)
    if dis is not None:
        dis.show(img)

    if os.path.exists(SNAP_FLAG):
        try:
            os.remove(SNAP_FLAG)
            img.save(SNAP_PATH)
            print(f"[快照] 已保存 {SNAP_PATH}")
        except Exception as e:
            print("[快照] 失败:", e)

    # 每 50 帧一行，ssh 里能确认程序活着、串口在发什么
    _frame_cnt += 1
    if _frame_cnt % 50 == 0:
        print(f"[运行] {_frame_cnt} 帧，颜色码=0x{_send_code:02X}，本帧目标 {len(objs)} 个")
