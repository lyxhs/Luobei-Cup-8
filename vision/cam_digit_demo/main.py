# 数字牌识别 demo —— MaixVision 里点运行就能看，不占服务、不改服务
#
# 用途：现场快速看"找牌 + 识别"的效果，画面上直接显示框和数字。
# 比赛实跑不要用这个，用 web_test.py 那套（有投票、闸门、网页）。
#
# 串口：跟电控对齐的 6 字节帧，AA 55 01 23 <digit> <CRC8>
#       数字 01/02/03，没认出来发 00；500ms 一帧

from maix import camera, display, image, nn, app, _maix
import os
import math
import signal
import sys
import time as pytime

# MaixPy 默认只接管 SIGINT/SIGILL/SIGABRT，SIGTERM 走的是系统默认动作：
# 进程被直接杀掉，来不及释放相机/VI 缓冲，下一次启动容易撞上
# "No buffer space available" 或 SIGSEGV。这里把 SIGTERM 也转成正常退出，
# 让主循环自己收尾（见文件末尾的清理代码）。
def _on_sigterm(signum, frame):
    print("收到 SIGTERM，准备退出", flush=True)
    app.set_exit_flag(True)
    # 与 MaixPy 自带的 SIGINT 处理一致：MaixCAM 必须调用
    # _maix.util.do_exit_function() 释放多媒体资源，否则可能在
    # vpss_stop_grp 里卡成 D 状态，下一次启动报 No buffer space / SIGSEGV。
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    _maix.util.do_exit_function()
    sys.exit(0)

signal.signal(signal.SIGTERM, _on_sigterm)

# ---------------- 配置 ----------------
# 模型优先用同目录那份（MaixVision 跑的时候会把它放到 /tmp，所以这里主要靠设备路径）
_HERE = os.path.dirname(os.path.abspath(__file__))
# 336785 是用当前裁切素材重训的新版（val_acc 100%，labels 1/2/3，224x224）；
# 找不到时依次回退到旧的 333104 / 335236
MODEL = os.path.join(_HERE, "model_336785.mud")
if not os.path.exists(MODEL):
    MODEL = "/root/models/336785/model_336785.mud"
if not os.path.exists(MODEL):
    MODEL = "/root/cam_digit_demo/model_336785.mud"
if not os.path.exists(MODEL):
    MODEL = "/root/models/333104/model_333104.mud"
if not os.path.exists(MODEL):
    MODEL = "/root/models/335236/model_335236.mud"

CAM_W, CAM_H = 640, 480

UART_DEV = "/dev/ttyS1"     # ttyS0 被 MaixVision 的 comm 协议占着，别用
UART_BAUD = 115200
CMD_ROUTE = 0x23            # 路线牌：1 字节数字
SEND_INTERVAL_MS = 500      # 电控要求 500ms 一帧
KEEP_LAST_MS = 800          # 丢目标后先保持一会儿再报 00，防单帧抖

# 找牌参数（和 signlock.py 同一套阈值）
TH_DOT = [[62, 100, -25, 45, 8, 127], [45, 100, 40, 127, 25, 127]]
TH_DOT_LOW = [[40, 100, -30, 50, 5, 127]]
TH_RED = [[15, 100, 35, 127, 15, 127]]
MIN_DOTS = 10
MAX_DOTS = 120
PAD = 1.45

MIN_SIDE = 40               # 框太小直接跳过（太远了认不出来）

# 投票 / 迟滞（参考 cam_digit/decide.py，适配单视角 demo）
VOTE_N = 5                  # 看最近 5 次有效结果
VOTE_KEEP = 3               # 5 次里至少 3 次同一个数
REJECT_PROB = 0.55          # 单帧置信度低于此值直接丢，不进投票
DIGIT_MIN_PROB = 0.65       # 投票窗口内平均置信度门槛
DIGIT_MIN_DWELL_MS = 500    # 已锁定数字后，换数字要稳定驻留 0.5s
VOTE_GAP_MS = 1500          # 超过 1.5s 没有有效票则清空投票窗口
if os.environ.get("RELAX", "0") == "1":
    VOTE_KEEP = 2
    REJECT_PROB = 0.40
    DIGIT_MIN_PROB = 0.50
    DIGIT_MIN_DWELL_MS = 200

# 可选：已有 YOLO 检测模型（335220，单类 sign，只找牌不认数字）
# 默认关闭；设置 YOLO_MODEL=/root/models/335220/model_335220.mud 时优先用它找框，
# 检不到框再回退到亮斑聚类。注意：335220 之前在相机上实测 conf 0.2/0.35 都是 0 框。
YOLO_MODEL = os.environ.get("YOLO_MODEL", "")
YOLO_CONF = float(os.environ.get("YOLO_CONF", "0.35"))


# ---------------- 找牌 ----------------
def _dots(img, th, area_min=2, max_side=48):
    pts = []
    try:
        blobs = img.find_blobs(th, area_threshold=area_min, merge=True)
    except Exception:
        return pts
    cand = []
    for b in blobs:
        x, y, w, h = b.rect()
        if w < 1 or h < 1 or w > max_side or h > max_side:
            continue
        cand.append((w * h, x + w / 2.0, y + h / 2.0))
    if len(cand) > MAX_DOTS:
        cand.sort(reverse=True)
        cand = cand[:MAX_DOTS]
    return [(cx, cy) for _, cx, cy in cand]


def _cluster(pts):
    n = len(pts)
    if n == 0 or n > MAX_DOTS:
        return []
    nn_list = []
    for i in range(n):
        d = 1e9
        for j in range(n):
            if i != j:
                d = min(d, math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1]))
        nn_list.append(d)
    nn_list.sort()
    step = nn_list[len(nn_list) // 2] if nn_list else 8.0
    thr = max(4.0, step * 2.2)

    parent = list(range(n))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i in range(n):
        for j in range(i + 1, n):
            if math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1]) <= thr:
                a, b = find(i), find(j)
                if a != b:
                    parent[a] = b

    groups = {}
    for i in range(n):
        groups.setdefault(find(i), []).append(pts[i])
    return max(groups.values(), key=len) if groups else []


def _red_box(img):
    try:
        reds = img.find_blobs(TH_RED, area_threshold=200, merge=True)
    except Exception:
        return None
    best, best_l = None, -1.0
    for b in reds:
        x, y, w, h = b.rect()
        if w < 14 or h < 14:
            continue
        if max(w, h) > 0.7 * min(img.width(), img.height()):
            continue
        try:
            lum = float(img.get_statistics(roi=(x, y, w, h)).l_mean())
        except Exception:
            lum = 0.0
        if lum > best_l:
            best_l, best = lum, (x, y, w, h)
    if best is None:
        return None
    side = max(best[2], best[3]) * 1.15
    cx, cy = best[0] + best[2] / 2.0, best[1] + best[3] / 2.0
    side = min(side, min(img.width(), img.height()))
    x = int(max(0, min(img.width() - side, cx - side / 2.0)))
    y = int(max(0, min(img.height() - side, cy - side / 2.0)))
    return (x, y, int(side))


def find_sign(img):
    """返回 (x, y, side) 或 None"""
    for th, area_min in ((TH_DOT, 2), (TH_DOT_LOW, 1)):
        grp = _cluster(_dots(img, th, area_min=area_min))
        if len(grp) >= MIN_DOTS:
            xs = [p[0] for p in grp]
            ys = [p[1] for p in grp]
            bw, bh = max(xs) - min(xs), max(ys) - min(ys)
            if bw < 6 or bh < 6:
                continue
            side = min(max(bw, bh) * PAD, min(img.width(), img.height()))
            cx = (min(xs) + max(xs)) / 2.0
            cy = (min(ys) + max(ys)) / 2.0
            x = int(max(0, min(img.width() - side, cx - side / 2.0)))
            y = int(max(0, min(img.height() - side, cy - side / 2.0)))
            return (x, y, int(side))
    return _red_box(img)


# ---------------- 识别 ----------------
def softmax(logits):
    if not logits:
        return []
    m = max(logits)
    e = [math.exp(v - m) for v in logits]
    s = sum(e) or 1.0
    return [v / s for v in e]


def classify_square(sq):
    """classify 有滞后：第一张返回全 0，必须连调两次取第二次
    返回的是 [(类别下标, 数值), ...] 且按数值从大到小排，不能拿位置当类别"""
    im = sq.copy()
    classifier.classify(im, softmax=False)
    ret = classifier.classify(im, softmax=False) or []
    per = {}
    for item in ret:
        if isinstance(item, (tuple, list)) and len(item) >= 2:
            per[int(item[0])] = float(item[1])
        else:
            per[len(per)] = float(item)
    n = len(classifier.labels) or (max(per) + 1 if per else 0)
    vals = [per.get(i, 0.0) for i in range(n)]
    total = sum(vals)
    if total <= 0:
        return None, 0.0
    if abs(total - 1.0) > 0.01:            # 还是 logits，先转成概率
        m = max(vals)
        e = [math.exp(v - m) for v in vals]
        s = sum(e) or 1.0
        vals = [v / s for v in e]
    idx = max(range(n), key=lambda i: vals[i])
    return str(classifier.labels[idx]), vals[idx]


# ---------------- 投票 / 迟滞 ----------------
class DigitVoter:
    """最近 VOTE_N 次有效识别里至少 VOTE_KEEP 次一致且平均置信度过门槛才认定；
    已认定后换数字需连续驻留 DIGIT_MIN_DWELL_MS，避免 1/2 来回跳。"""
    def __init__(self):
        self.reset()

    def reset(self):
        self.hist = []          # [(label, prob), ...]
        self.digit = None       # 已认定的数字
        self.pending = None     # (候选数字, 起始 ms)
        self.last_vote_ms = 0
        self.rejected = 0

    def feed(self, label, prob, now):
        if label not in ("1", "2", "3") or prob < REJECT_PROB:
            self.rejected += 1
            return self.digit
        if self.last_vote_ms and (now - self.last_vote_ms) > VOTE_GAP_MS:
            self.hist = []
            self.pending = None
        self.last_vote_ms = now
        self.hist.append((label, float(prob)))
        self.hist = self.hist[-VOTE_N:]

        votes = {}
        for lab, p in self.hist:
            votes[lab] = votes.get(lab, 0.0) + p
        best = max(votes, key=votes.get)
        cnt = sum(1 for lab, _ in self.hist if lab == best)
        avg = votes[best] / cnt if cnt else 0.0
        if cnt < VOTE_KEEP or avg < DIGIT_MIN_PROB:
            return self.digit

        if best == self.digit:
            self.pending = None
            return self.digit
        if self.pending is None or self.pending[0] != best:
            self.pending = (best, now)
            return self.digit
        if now - self.pending[1] >= DIGIT_MIN_DWELL_MS:
            self.digit = best
            self.pending = None
        return self.digit


# ---------------- 可选 YOLO 找牌 ----------------
_yolo = None
_yolo_tried = False


def _get_yolo():
    global _yolo, _yolo_tried
    if not YOLO_MODEL or _yolo_tried:
        return _yolo
    _yolo_tried = True
    for name in ("YOLOv5", "YOLO11"):
        cls = getattr(nn, name, None)
        if cls is None:
            continue
        try:
            _yolo = cls(model=YOLO_MODEL)
            print("YOLO 找牌:", YOLO_MODEL, name, "conf=%.2f" % YOLO_CONF, flush=True)
            return _yolo
        except Exception as exc:
            print("YOLO 加载失败 %s: %s" % (name, exc), flush=True)
    return None


def _yolo_box(img):
    det = _get_yolo()
    if det is None:
        return None
    try:
        objs = det.detect(img, conf_th=YOLO_CONF, iou_th=0.45)
    except Exception as exc:
        print("YOLO 检测异常:", exc, flush=True)
        return None
    if not objs:
        return None
    best = max(objs, key=lambda o: o.score)
    bw, bh = int(best.w), int(best.h)
    side = int(max(bw, bh) * 1.15)
    side = max(8, min(side, min(img.width(), img.height())))
    cx, cy = best.x + bw / 2.0, best.y + bh / 2.0
    x = int(max(0, min(img.width() - side, cx - side / 2.0)))
    y = int(max(0, min(img.height() - side, cy - side / 2.0)))
    return (x, y, side)


# ---------------- 串口 ----------------
def crc8(data):
    c = 0
    for b in data:
        c ^= b
        for _ in range(8):
            c = ((c << 1) ^ 0x07) & 0xFF if (c & 0x80) else ((c << 1) & 0xFF)
    return c


def build_frame(cmd, data):
    body = bytes([len(data), cmd]) + bytes(data)
    return b"\xAA\x55" + body + bytes([crc8(body)])


# ---------------- 启动 ----------------
classifier = nn.Classifier(model=MODEL)
print("模型:", MODEL, "类别:", classifier.labels, flush=True)

cam = camera.Camera(CAM_W, CAM_H)

# 手动曝光（可选）：EXPOSURE_US=600 GAIN=100 这样启动就锁死曝光，
# 避免自动曝光在暗处把 LED 亮斑拖爆、点阵糊成一团。默认 0 = 自动。
EXP_US = int(os.environ.get("EXPOSURE_US", "0"))
GAIN = int(os.environ.get("GAIN", "0"))
if EXP_US > 0:
    try:
        cam.exposure(EXP_US)
        if GAIN > 0:
            cam.gain(GAIN)
        print("曝光锁定: %d us, 增益 %d" % (EXP_US, GAIN), flush=True)
    except Exception as exc:
        print("曝光设置失败:", exc, flush=True)

disp = None
try:
    disp = display.Display()
except Exception as exc:
    print("显示器不可用（无头模式继续跑）:", exc, flush=True)

uart = None
try:
    import os as _os
    _os.system("stty -F %s 115200 raw -echo 2>/dev/null" % UART_DEV)
    # ttyS1 的 A19/A18 出厂不是串口功能，先设 pinmap，否则 tty 写入计数会涨、
    # 但数据到不了引脚，串口上一帧都收不到（110a373 曾修过，被 c5d96fd 覆盖丢掉了）
    _UART_PINS = {
        "/dev/ttyS0": ("A16", "UART0_TX", "A17", "UART0_RX"),
        "/dev/ttyS1": ("A19", "UART1_TX", "A18", "UART1_RX"),
    }.get(UART_DEV)
    if _UART_PINS:
        from maix import pinmap
        pinmap.set_pin_function(_UART_PINS[0], _UART_PINS[1])
        pinmap.set_pin_function(_UART_PINS[2], _UART_PINS[3])
        print("引脚复用:", _UART_PINS[0], _UART_PINS[1], _UART_PINS[2], _UART_PINS[3], flush=True)
    from maix import uart
    uart = uart.UART(UART_DEV, UART_BAUD)
    print("串口已打开:", UART_DEV, flush=True)
except Exception as exc:
    print("串口打开失败（不影响画面）:", exc, flush=True)

# ---------------- 主循环 ----------------
now = int(pytime.time() * 1000)
last_tx = 0
last_seen = 0               # 最近一次有效看到牌的时间
n = 0
voter = DigitVoter()

while not app.need_exit():
    img = cam.read()
    n += 1
    now = int(pytime.time() * 1000)

    box = None
    if YOLO_MODEL:
        box = _yolo_box(img)
    if box is None:
        box = find_sign(img)
    label, prob = None, 0.0
    side = 0

    if box is not None:
        x, y, side = box
        img.draw_rect(x, y, side, side, color=image.COLOR_GREEN, thickness=2)
        if side >= MIN_SIDE:
            try:
                sq = img.crop(x, y, side, side)
                sq = sq.resize(224, 224)
                label, prob = classify_square(sq)
            except Exception as exc:
                print("识别异常:", exc, flush=True)
        if label:
            img.draw_string(x, max(0, y - 20), "%s %.2f" % (label, prob),
                            color=image.COLOR_GREEN, scale=1.2)
        else:
            img.draw_string(x, max(0, y - 20), "?", color=image.COLOR_YELLOW, scale=1.2)
    else:
        img.draw_string(4, 4, "no sign", color=image.COLOR_RED, scale=1.0)

    # 投票 / 迟滞
    if label in ("1", "2", "3") and prob >= REJECT_PROB:
        last_seen = now
        voted = voter.feed(label, prob, now)
    else:
        if label is not None:
            voter.rejected += 1
        voted = voter.digit
    if label and voted:
        img.draw_string(4, 4, "v=%s" % voted, color=image.COLOR_YELLOW, scale=1.0)

    # 超过 KEEP_LAST_MS 没有有效识别就清空投票/认定，避免旧结论粘住
    if last_seen and (now - last_seen) > KEEP_LAST_MS:
        voter.reset()
        last_seen = 0

    # 串口：500ms 一帧，没认出来也发 00
    code = 0
    if voter.digit is not None and last_seen and (now - last_seen) <= KEEP_LAST_MS:
        code = int(voter.digit)

    if uart is not None and (now - last_tx) >= SEND_INTERVAL_MS:
        last_tx = now
        try:
            frame = build_frame(CMD_ROUTE, [code])
            uart.write(frame)
            print("TX %s" % frame.hex().upper(), flush=True)
        except Exception as exc:
            print("串口写失败:", exc, flush=True)

    if n % 30 == 0:
        print("[%d] box=%s raw=%s %.2f vote=%s 发=%02X" % (
            n, box, label, prob, voter.digit, code), flush=True)

    if disp is not None:
        try:
            disp.show(img)
        except Exception as exc:
            print("显示失败，后续只跑识别:", exc, flush=True)
            disp = None

# ---------------- 正常退出 ----------------
# 走到这里说明 app.need_exit() 为 True（收到 SIGTERM 或其它退出请求），
# 按 串口 → 显示 → 相机 的顺序释放资源，保证下一次启动能直接拿到相机。
print("退出主循环，释放资源...", flush=True)
try:
    if uart is not None:
        uart.close()
        print("串口已关闭", flush=True)
except Exception as exc:
    print("关闭串口异常:", exc, flush=True)
try:
    if disp is not None:
        disp.close()
        print("显示已关闭", flush=True)
except Exception as exc:
    print("关闭显示异常:", exc, flush=True)
try:
    if cam is not None and not cam.is_closed():
        cam.close()
        print("相机已关闭", flush=True)
except Exception as exc:
    print("关闭相机异常:", exc, flush=True)
print("资源释放完成，正常退出", flush=True)
