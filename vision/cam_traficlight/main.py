# ============================================================
#    ① 用 YOLO 模型找出画面里的灯牌，画框
#    ② 把检测框发给 MaixVision（comm 协议，能在电脑上看到框）
#    ③ 【可选】对每个框用 HSV 判断真实颜色，通过串口发给主控
#
#   只想看 YOLO 的检测效果：
#      把 ENABLE_COLOR_JUDGE 改成 False
#
#   想给主控发颜色：
#      保持 ENABLE_COLOR_JUDGE = True 且 ENABLE_UART = True
#      确认 UART_DEV 填的是你接线的那个串口（默认 /dev/ttyS1）
#
#   串口协议（和电控 bsp/bsp_vision_uart.c 对齐，2026-12 改版）：
#      帧格式：AA 55 LEN CMD DATA CRC8
#          · LEN  = DATA 的字节数（这里是 1）
#          · CMD  = 0x22（红绿灯），DATA 1 字节
#          · CRC8 = 多项式 0x07、初值 0x00，覆盖 LEN + CMD + DATA
#      灯色编码：00 灭 / 01 红 / 02 绿 / 03 黄
#      ⚠ 注意绿灯是 02、黄灯是 03 —— 跟老版「黄 02 绿 03」正好反过来
#      10Hz 发送；没有目标时保持 300ms 再报 00，防止乱跳
# ============================================================

from maix import camera, display, image, nn, app, comm

import struct
import os
import time as pytime
import numpy as np


# ============================================================
#  一、配置区（要改参数就改这里）
# ============================================================

# ---------- 模型 ----------
# 优先用「脚本同目录」的模型：整个文件夹拷到哪都能跑。
# 没有才退回设备的标准模型目录。
_HERE = os.path.dirname(os.path.abspath(__file__))
model_path = os.path.join(_HERE, "model_333606.mud")
if not os.path.exists(model_path):
    model_path = "/root/models/maixhub/333606/model_333606.mud"

# ---------- YOLO 检测参数 ----------
CONF_TH = 0.5      # 置信度阈值：低于这个值的检测框扔掉（越大越严格）
IOU_TH  = 0.45     # NMS 阈值：重叠太多的框只保留一个

# ---------- 原功能：把检测框发给 MaixVision ----------
report_on = True
APP_CMD_DETECT_RES = 0x02

# ---------- 新功能：颜色二次判断 ----------
ENABLE_COLOR_JUDGE = True    # 👈 总开关：不想用颜色判断就改成 False

# ---------- 主控串口（协议见电控 bsp_vision_uart.c）----------
ENABLE_UART      = True          # 不想发串口就改成 False
UART_DEV         = "/dev/ttyS1"  # 电控接这个；ttyS0 被 MaixVision 占着，别用
UART_BAUD        = 115200        # 必须和 STM32 huart2 一致（bsp_vision_uart.c）
SEND_INTERVAL_MS = 500           # 重发间隔 → 2Hz；验收要求「每 500ms 一帧」
OFF_HOLD_MS      = 300           # 丢目标后等这么久再报「灭」，防止单帧漏检闪灭

# ---------- 远程抓图（调参用）----------
SNAP_FLAG = "/tmp/snap.flag"     # ssh 里 touch 一下这个文件，程序就存一张当前画面
SNAP_PATH = "/tmp/snap.jpg"      # 存到这儿，再 scp 回电脑看


# ============================================================
#  二、颜色判断模块（独立的一块，不想要可以整段删掉）
# ============================================================
class ColorJudge:

    def __init__(self):
        self.enable = True

        # ---- 过曝和灰白剔除 ----
        self.v_highlight = 230   # V 超过这个值 = 过曝高光，不要（0~255）
        self.s_min = 70          # S 低于这个值 = 灰白，不要（0~255）
        self.min_valid = 40      # 有效像素少于这个数，判不出来

        # ---- 颜色范围（HSV 里的 H，OpenCV 标准 0~180）----
        # 红色跨了 0 点，所以是两段
        self.h_red = [(0, 10), (170, 180)]
        self.h_yellow = (20, 38)
        self.h_green = (45, 95)

        # ---- 权重（红色和绿色加权，补偿它们被过曝稀释）----
        self.w_red = 1.4
        self.w_green = 1.3
        self.w_yellow = 1.0

        # ---- 最终结果至少占多少比例才算数 ----
        self.min_ratio = 0.25

        # ---- 调试开关：打开会打印每种颜色的像素数量 ----
        self.debug = False

    # ---------- 工具：图像转 numpy ----------
    @staticmethod
    def img_to_numpy(img):
        """把 maix 的 Image 转成 numpy 数组，方便做数学运算"""
        # 不同 MaixPy 版本方法名不一样，挨个试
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

    # ---------- 工具：裁剪 ----------
    @staticmethod
    def crop(img, x, y, w, h):
        """裁剪出框里的画面"""
        try:
            return img.crop(x, y, w, h)
        except Exception:
            pass
        try:
            return img.crop((x, y, w, h))
        except Exception:
            pass
        raise RuntimeError("crop 调用失败")

    # ---------- 核心：RGB 转 HSV ----------
    @staticmethod
    def rgb_to_hsv(rgb):
        """
        输入 RGB 数组（0~255），输出 h(0~180), s(0~255), v(0~255)
        这是 OpenCV 用的 HSV 范围
        """
        f = rgb.astype(np.float32) / 255.0
        r, g, b = f[:, :, 0], f[:, :, 1], f[:, :, 2]

        maxc = np.maximum(np.maximum(r, g), b)   # 三通道最大值
        minc = np.minimum(np.minimum(r, g), b)   # 三通道最小值
        delta = maxc - minc

        v = maxc                                  # V = 最大值
        s = np.where(maxc > 1e-6, delta / np.maximum(maxc, 1e-6), 0.0)

        h = np.zeros_like(maxc)
        mask = delta > 1e-6

        # 哪个通道最大，就用对应公式算 H
        m = mask & (maxc == r)
        h[m] = ((g[m] - b[m]) / delta[m]) % 6.0

        m = mask & (maxc == g) & (maxc != r)
        h[m] = ((b[m] - r[m]) / delta[m]) + 2.0

        m = mask & (maxc == b) & (maxc != r) & (maxc != g)
        h[m] = ((r[m] - g[m]) / delta[m]) + 4.0

        h = h * 60.0 / 2.0      # 0~360 转成 0~180

        return h, s * 255.0, v * 255.0

    # ---------- 核心：判断一个框的颜色 ----------
    def judge(self, img, box):
        """
        输入：整张图 + YOLO 给的框
        输出："red" / "yellow" / "green"，判不出来返回 None
        """
        if not self.enable:
            return None

        # 1) 裁剪出框里的画面
        try:
            roi = self.crop(img, box.x, box.y, box.w, box.h)
        except Exception as e:
            if self.debug:
                print("[颜色] 裁剪失败:", e)
            return None

        # 2) 转 numpy，再转 HSV
        try:
            rgb = self.img_to_numpy(roi)
            h, s, v = self.rgb_to_hsv(rgb)
        except Exception as e:
            if self.debug:
                print("[颜色] 转换失败:", e)
            return None

        # 3) 剔除过曝（太亮）和灰白（没颜色）的像素
        valid = (v <= self.v_highlight) & (s >= self.s_min)
        n_valid = int(valid.sum())

        if n_valid < self.min_valid:
            if self.debug:
                print(f"[颜色] 有效像素太少: {n_valid}")
            return None

        hv = h[valid]     # 只保留有效像素的 H 值

        # 4) 数每种颜色有多少像素
        n_red = 0
        for lo, hi in self.h_red:
            n_red += int(((hv >= lo) & (hv <= hi)).sum())
        n_yellow = int(((hv >= self.h_yellow[0]) & (hv <= self.h_yellow[1])).sum())
        n_green = int(((hv >= self.h_green[0]) & (hv <= self.h_green[1])).sum())

        if self.debug:
            print(f"[颜色] valid={n_valid} red={n_red} "
                  f"yellow={n_yellow} green={n_green}")

        # 5) 加权后比大小
        scores = {
            "red":    n_red * self.w_red,
            "yellow": n_yellow * self.w_yellow,
            "green":  n_green * self.w_green,
        }
        best = max(scores, key=scores.get)

        if scores[best] <= 0:
            return None

        # 6) 占比太低说明颜色不明确，不报
        raw = {"red": n_red, "yellow": n_yellow, "green": n_green}
        if raw[best] / float(n_valid) < self.min_ratio:
            return None

        return best


# ============================================================
#  三、主控串口（独立模块，可随开随关）
# ============================================================
class MainUart:
    """
    协议（对应电控 bsp/bsp_vision_uart.c，2026-12 改版）：

        帧格式：  AA   55   LEN   CMD   DATA...   CRC8
                 帧头  帧头  长度  命令  数据     校验
                 定长 1 字节，LEN 只算 DATA，不含 CMD 和 CRC

        本例： LEN=1、CMD=0x22（红绿灯）、DATA=灯色
               DATA: 0x00 灭 / 0x01 红 / 0x02 绿 / 0x03 黄
        校验： CRC8，多项式 0x07，初值 0x00，只算 LEN+CMD+DATA

    注意 1：颜色必须按「名字」查表，不能拿 YOLO 的 class_id 直接发。
            333606 的类别顺序是 green=0 / red=1 / yellow=2，
            跟协议里的 红=1 / 绿=2 / 黄=3 完全对不上，直接发会串色。
    注意 2：绿灯是 02、黄灯是 03（老版是黄 02、绿 03），改协议时最容易踩。
    """

    CMD_LIGHT = 0x22                                  # 命令字：红绿灯
    CODE = {"red": 0x01, "green": 0x02, "yellow": 0x03}
    OFF  = 0x00

    @staticmethod
    def crc8(data):
        """CRC8：多项式 0x07、初值 0x00、不反转、不异或。
        必须和电控 Vision_Crc8Byte() 完全一致，否则对面每帧都校验失败。"""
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
        """把 CMD + DATA 打包成一帧：AA 55 LEN CMD DATA CRC8"""
        data = bytes(data)
        payload = bytes([len(data), cmd]) + data   # LEN 只数 DATA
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

        # 引脚映射：UART1(ttyS1) 的 A19/A18 出厂不是串口功能，
        # 不显式设置的话串口能"打开"、数据却发不到引脚上（Sipeed 文档明确要求）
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
        """发一帧灯色（CMD 0x22），内部按 SEND_INTERVAL_MS 节流（现为 500ms = 2Hz）"""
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
            if not self._tx_error:      # 只报一次，避免刷屏
                print("[串口] 发送失败:", e)
                self._tx_error = True

    def send_color(self, color):
        """按颜色名发送，比如 "red"。不认识的颜色直接忽略"""
        code = self.CODE.get(color)
        if code is None:
            return False
        self.send_code(code)
        return True


# ============================================================
#  四、加载模型、打开摄像头
# ============================================================

# 加载 YOLO 模型
detector = nn.YOLOv5(model=model_path)

# 打开摄像头：分辨率直接用模型要求的输入尺寸
cam = camera.Camera(detector.input_width(),
                    detector.input_height(),
                    detector.input_format())

# 打开显示（会把画面投到 MaixVision 或设备屏幕）
dis = display.Display()

# comm 协议：把检测框发给 MaixVision
p = comm.CommProtocol(buff_size=1024)

# 颜色判断器（独立模块）
color_judge = ColorJudge()
color_judge.enable = ENABLE_COLOR_JUDGE

# 主控串口（独立模块）
main_uart = MainUart()

print(f"[启动] 模型输入 {detector.input_width()}x{detector.input_height()}，"
      f"类别 {detector.labels}")
print(f"[启动] 颜色判断={'开' if ENABLE_COLOR_JUDGE else '关'}")


# ============================================================
#  五、检测结果编码（原 main.py 的功能，别改）
# ============================================================
def encode_objs(objs):
    """
    把检测结果打包成二进制，发给 MaixVision
    格式：2B x + 2B y + 2B w + 2B h + 2B 类别 + 4B 置信度
    """
    body = b''
    for obj in objs:
        body += struct.pack("<hhHHHf",
                            obj.x, obj.y, obj.w, obj.h,
                            obj.class_id, obj.score)
    return body


# ============================================================
#  六、主循环
# ============================================================
_last_seen_ms = 0             # 最后一次判出颜色的时刻
_send_code    = MainUart.OFF  # 当前要发给主控的码
_frame_cnt    = 0             # 帧计数，只用于心跳日志

while not app.need_exit():

    # ---- 1. 读一帧画面 ----
    img = cam.read()

    # ---- 2. YOLO 检测 ----
    objs = detector.detect(img, conf_th=CONF_TH, iou_th=IOU_TH)

    # ---- 3. 把检测框发给 MaixVision（原功能）----
    if len(objs) > 0 and report_on:
        body = encode_objs(objs)
        p.report(APP_CMD_DETECT_RES, body)

    # ---- 4. 逐个处理检测框 ----
    best_color = None       # 本帧最可信的颜色

    for obj in objs:

        # 画框（原功能）
        img.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_RED)

        # 显示 YOLO 说的类别（原功能）
        yolo_label = f'{detector.labels[obj.class_id]}: {obj.score:.2f}'
        img.draw_string(obj.x, obj.y, yolo_label,
                        color=image.COLOR_RED, scale=1.0)

        # ---- 新功能：颜色二次判断 ----
        if ENABLE_COLOR_JUDGE:
            color = color_judge.judge(img, obj)
            if color is not None:
                # 在框下面显示真实颜色
                img.draw_string(obj.x, obj.y + 18,
                                f"-> {color}",
                                color=image.COLOR_GREEN, scale=1.0)

                # 选置信度最高的那个颜色作为本帧结果
                if best_color is None or obj.score > best_color[1]:
                    best_color = (color, obj.score)

    # ---- 5. 串口发给主控：AA 55 01 22 <code> <crc> ----
    #      判出颜色就发；没有目标时先保持 OFF_HOLD_MS，再报 0x00（灭），
    #      避免单帧漏检让颜色在「红 / 灭」之间乱跳。
    #      CODE 已按新协议排好：红 01 / 绿 02 / 黄 03。
    if ENABLE_UART and ENABLE_COLOR_JUDGE:
        now_ms = int(pytime.time() * 1000)
        if best_color is not None:
            _last_seen_ms = now_ms
            _send_code = MainUart.CODE[best_color[0]]
        elif now_ms - _last_seen_ms > OFF_HOLD_MS:
            _send_code = MainUart.OFF
        main_uart.send_code(_send_code)

    # ---- 6. 显示画面 ----
    dis.show(img)

    # ---- 6.5 远程抓图：ssh 里 touch /tmp/snap.flag，就把当前帧存成 jpg ----
    #      调阈值、看现场都靠它，不用 MaixVision、不用停程序
    if os.path.exists(SNAP_FLAG):
        try:
            os.remove(SNAP_FLAG)
            img.save(SNAP_PATH)
            print(f"[快照] 已保存 {SNAP_PATH}")
        except Exception as e:
            print("[快照] 失败:", e)

    # ---- 7. 心跳日志：每 50 帧一行，ssh 里能确认程序还活着、串口在发什么 ----
    _frame_cnt += 1
    if _frame_cnt % 50 == 0:
        print(f"[运行] {_frame_cnt} 帧，颜色码=0x{_send_code:02X}，本帧目标 {len(objs)} 个")
