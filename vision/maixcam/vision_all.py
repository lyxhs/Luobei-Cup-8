# vision_all.py - 红绿灯 + 数字 一起识别（给 STM32 发串口）
# 用法: python3 vision_all.py          无界面（打印结果）
#       python3 vision_all.py --ui     带界面（MaixVision 预览）
#
# 与 web_test.py 同步的最新版逻辑:
#   - 数字推理用 FIT_FILL（训练时就是整帧拉伸，必须一致）
#   - 距离自适应: 红板最大边 > 0.6*短边 用整帧, 否则裁红板 1.2 倍
#   - 最近 5 次分类做投票, 至少 3 票一致且平均置信度 >= 0.65 才更新
#   - 红绿灯连续 3 帧一致才切换
#   - 串口协议不变: 0xAA <code> 0x55
#       红/黄/绿 = 0x01 / 0x02 / 0x03
#       数字     = 0x20 + n
import math
import os
import sys

from maix import app, camera, display, image, nn, time

# ===== 红绿灯阈值（LAB）=====
TH = {
    "RED":    [[15, 100, 35, 127, 15, 127]],
    "YELLOW": [[45, 100, -30, 35, 40, 127]],
    "GREEN":  [[15, 100, -128, -25, -25, 90]],
}
COL = {"RED": image.COLOR_RED, "YELLOW": image.COLOR_YELLOW, "GREEN": image.COLOR_GREEN}

LIGHT_MIN_AREA = 800      # 红绿灯最小面积
ROI_FULL_RATIO = 0.6      # 红板最大边超过短边的这个比例 -> 认为很近, 用整帧
ROI_MARGIN = 1.2          # 远处裁红板时的外扩倍数
VOTE_N = 5                # 投票窗口
VOTE_KEEP = 3             # 至少几票一致
DIGIT_MIN_PROB = 0.65     # 平均置信度下限
LIGHT_STABLE_N = 3        # 红绿灯连续多少帧一致才切换

MODEL_MUD = "/root/models/332658/model_332658.mud"
SERIAL_DEV = "/dev/serial0"

# ===== 数字模型 =====
try:
    classifier = nn.Classifier(model=MODEL_MUD)
except Exception as exc:
    print("model load failed: %s" % exc, flush=True)
    classifier = None

# ===== 串口（给 STM32，/dev/serial0 = ttyS0）=====
try:
    uart_fd = os.open(SERIAL_DEV, os.O_RDWR | os.O_NONBLOCK)
except Exception:
    uart_fd = -1


def send(code):
    if uart_fd >= 0:
        try:
            os.write(uart_fd, bytes([0xAA, code, 0x55]))
        except Exception:
            pass


def softmax(logits):
    m = max(p for _, p in logits)
    exps = [(i, math.exp(p - m)) for i, p in logits]
    s = sum(e for _, e in exps) or 1.0
    return [(i, e / s) for i, e in exps]


def find_big_red(img):
    best = None
    best_area = 0
    for b in img.find_blobs(TH["RED"], area_threshold=LIGHT_MIN_AREA, merge=True):
        if b.area() > best_area:
            best_area = b.area()
            best = b
    return best


def digit_roi(img):
    """返回 (box, blob)；box=None 表示用整帧"""
    b = find_big_red(img)
    if b is None:
        return None, None
    w, h = img.width(), img.height()
    if max(b.w(), b.h()) > ROI_FULL_RATIO * min(w, h):
        return None, b
    bw, bh = b.w() * ROI_MARGIN, b.h() * ROI_MARGIN
    x1 = max(0, int(b.cx() - bw / 2))
    y1 = max(0, int(b.cy() - bh / 2))
    x2 = min(w, int(b.cx() + bw / 2))
    y2 = min(h, int(b.cy() + bh / 2))
    if x2 - x1 < 24 or y2 - y1 < 24:
        return None, b
    return (x1, y1, x2 - x1, y2 - y1), b


def classify_digit(img):
    box, _ = digit_roi(img)
    src = img.crop(*box) if box else img
    if classifier is None:
        return None, 0.0
    try:
        res = classifier.classify(src, fit=image.Fit.FIT_FILL, softmax=False)
    except TypeError:
        # 老版本 MaixPy 没有 fit 参数
        res = classifier.classify(src)
    except Exception as exc:
        print("classify error: %s" % exc, flush=True)
        return None, 0.0
    if not res:
        return None, 0.0
    idx, prob = max(softmax(res), key=lambda x: x[1])
    return classifier.labels[idx], prob


def main():
    cam = camera.Camera(640, 480)
    use_ui = "--ui" in sys.argv
    disp = display.Display() if use_ui else None
    frame = 0
    last_print = 0
    digit_hist = []
    last_cand = None
    cand_count = 0
    stable_light = None
    stable_digit = None
    stable_prob = 0.0

    while not app.need_exit():
        img = cam.read()
        frame += 1

        # ---------- 红绿灯（每帧，3 帧防抖）----------
        light = None
        best_area = 0
        for name, th in TH.items():
            for b in img.find_blobs(th, area_threshold=LIGHT_MIN_AREA, merge=True):
                if b.area() > best_area:
                    best_area = b.area()
                    light = name
        if light == last_cand:
            cand_count += 1
        else:
            last_cand = light
            cand_count = 1
        if cand_count >= LIGHT_STABLE_N and light != stable_light:
            stable_light = light
            send({"RED": 0x01, "YELLOW": 0x02, "GREEN": 0x03}[light])

        # ---------- 数字（每 10 帧一次，5 帧投票）----------
        if frame % 10 == 0:
            d, p = classify_digit(img)
            if d:
                digit_hist.append((d, p))
                if len(digit_hist) > VOTE_N:
                    digit_hist.pop(0)
                votes = {}
                for dd, _ in digit_hist:
                    votes[dd] = votes.get(dd, 0) + 1
                top = max(votes, key=votes.get)
                if votes[top] >= VOTE_KEEP:
                    ps = [pp for dd, pp in digit_hist if dd == top]
                    avg = sum(ps) / len(ps)
                    if avg >= DIGIT_MIN_PROB and top != stable_digit:
                        stable_digit = top
                        stable_prob = avg
                        send(0x20 + int(top))

        # ---------- 界面 ----------
        if use_ui and disp is not None:
            if stable_light:
                img.draw_string(4, 4, "LIGHT " + stable_light, color=COL[stable_light], scale=1.3)
            if stable_digit:
                img.draw_string(4, 34, "DIGIT %s %.2f" % (stable_digit, stable_prob),
                                color=image.COLOR_GREEN, scale=1.3)
            disp.show(img)

        # ---------- 打印（每秒一次）----------
        now = time.ticks_ms()
        if now - last_print >= 1000:
            last_print = now
            print("LIGHT %s  DIGIT %s  prob %.2f" % (stable_light, stable_digit, stable_prob), flush=True)


main()
