# 红绿灯识别：YOLO 找灯牌，再对框内做 HSV 判色，结果经串口发给主控。
# 串口协议跟电控 bsp/bsp_vision_uart.c 对齐：AA 55 LEN CMD DATA CRC8
# 灯色 00 灭 / 01 红 / 02 绿 / 03 黄，500ms 发一帧，没目标也要照发 00。
# 检测框另外用 comm 协议投给 MaixVision，方便在电脑上看效果。

from maix import camera, display, image, nn, app, comm

import struct
import os
import time as pytime
import numpy as np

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
SEND_INTERVAL_MS = 500       # 2Hz，验收要求每 500ms 一帧
OFF_HOLD_MS = 300            # 丢目标后保持一会儿再报灭，防单帧漏检闪一下

SNAP_FLAG = "/tmp/snap.flag"  # touch 一下就存一张当前画面
SNAP_PATH = "/tmp/snap.jpg"


class ColorJudge:
    def __init__(self):
        self.enable = True
        self.v_highlight = 230    # 亮过这个算过曝
        self.s_min = 70           # 饱和度太低算灰白
        self.min_valid = 40       # 有效像素太少不判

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
    def img_to_numpy(img):
        # 各版本 MaixPy 方法名不一样，挨个试
        try:
            arr = img.to_numpy()
            if arr is not None:
                return arr
        except Exception:
            pass
        try:
            buf = img.to_bytes()
            return np.frombuffer(buf, dtype=np.uint8).reshape(
                img.height(), img.width(), 3)
        except Exception:
            pass
        try:
            buf = img.get_bytes()
            return np.frombuffer(buf, dtype=np.uint8).reshape(
                img.height(), img.width(), 3)
        except Exception:
            pass
        raise RuntimeError("图像转 numpy 失败")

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

    @staticmethod
    def rgb_to_hsv(rgb):
        # 自己算，不依赖 cv2。输出 h 0~180、s/v 0~255
        f = rgb.astype(np.float32) / 255.0
        r, g, b = f[:, :, 0], f[:, :, 1], f[:, :, 2]

        maxc = np.maximum(np.maximum(r, g), b)
        minc = np.minimum(np.minimum(r, g), b)
        delta = maxc - minc

        v = maxc
        s = np.where(maxc > 1e-6, delta / np.maximum(maxc, 1e-6), 0.0)

        h = np.zeros_like(maxc)
        mask = delta > 1e-6

        m = mask & (maxc == r)
        h[m] = ((g[m] - b[m]) / delta[m]) % 6.0
        m = mask & (maxc == g) & (maxc != r)
        h[m] = ((b[m] - r[m]) / delta[m]) + 2.0
        m = mask & (maxc == b) & (maxc != r) & (maxc != g)
        h[m] = ((r[m] - g[m]) / delta[m]) + 4.0

        h = h * 60.0 / 2.0
        return h, s * 255.0, v * 255.0

    def judge(self, img, box):
        # 返回 "red"/"yellow"/"green"，判不出来给 None
        if not self.enable:
            return None
        try:
            roi = self.crop(img, box.x, box.y, box.w, box.h)
        except Exception as e:
            if self.debug:
                print("[颜色] 裁剪失败:", e)
            return None
        try:
            rgb = self.img_to_numpy(roi)
            h, s, v = self.rgb_to_hsv(rgb)
        except Exception as e:
            if self.debug:
                print("[颜色] 转换失败:", e)
            return None

        # 过曝的高光和灰白的背景都不参与统计
        valid = (v <= self.v_highlight) & (s >= self.s_min)
        n_valid = int(valid.sum())
        if n_valid < self.min_valid:
            if self.debug:
                print(f"[颜色] 有效像素太少: {n_valid}")
            return None

        hv = h[valid]
        n_red = 0
        for lo, hi in self.h_red:
            n_red += int(((hv >= lo) & (hv <= hi)).sum())
        n_yellow = int(((hv >= self.h_yellow[0]) & (hv <= self.h_yellow[1])).sum())
        n_green = int(((hv >= self.h_green[0]) & (hv <= self.h_green[1])).sum())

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
    # 帧：AA 55 LEN CMD DATA CRC8，LEN 只数 DATA，CRC 覆盖 LEN+CMD+DATA
    # CRC8 多项式 0x07、初值 0x00，要和 Vision_Crc8Byte() 一致
    # 类别得按名字查表：333606 是 green=0/red=1/yellow=2，跟协议对不上
    # 另外绿灯是 02、黄灯是 03，老版是黄 02 绿 03，改协议最容易在这翻车

    CMD_LIGHT = 0x22
    CODE = {"red": 0x01, "green": 0x02, "yellow": 0x03}
    OFF = 0x00

    @staticmethod
    def crc8(data):
        crc = 0x00
        for b in data:
            crc ^= b
            for _ in range(8):
                if crc & 0x80:
                    crc = ((crc << 1) ^ 0x07) & 0xFF
                else:
                    crc = (crc << 1) & 0xFF
        return crc

    @classmethod
    def build_frame(cls, cmd, data):
        data = bytes(data)
        payload = bytes([len(data), cmd]) + data
        return b"\xAA\x55" + payload + bytes([cls.crc8(payload)])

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
        frame = self.build_frame(self.CMD_LIGHT, [code & 0xFF])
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


detector = nn.YOLOv5(model=model_path)
cam = camera.Camera(detector.input_width(),
                    detector.input_height(),
                    detector.input_format())
dis = display.Display()
p = comm.CommProtocol(buff_size=1024)

color_judge = ColorJudge()
color_judge.enable = ENABLE_COLOR_JUDGE
main_uart = MainUart()

print(f"[启动] 模型输入 {detector.input_width()}x{detector.input_height()}，"
      f"类别 {detector.labels}")
print(f"[启动] 颜色判断={'开' if ENABLE_COLOR_JUDGE else '关'}")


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

while not app.need_exit():
    img = cam.read()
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

    # 判出颜色就发；丢了目标先撑一会儿，超过 OFF_HOLD_MS 再报灭
    if ENABLE_UART and ENABLE_COLOR_JUDGE:
        now_ms = int(pytime.time() * 1000)
        if best_color is not None:
            _last_seen_ms = now_ms
            _send_code = MainUart.CODE[best_color[0]]
        elif now_ms - _last_seen_ms > OFF_HOLD_MS:
            _send_code = MainUart.OFF
        main_uart.send_code(_send_code)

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
