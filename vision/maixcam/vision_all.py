
# vision_all.py - 红绿灯 + 数字 一起识别（给 STM32 发串口）
# 用法: python3 vision_all.py          无界面（打印结果）
#       python3 vision_all.py --ui     带界面（MaixVision 预览）
import sys
import os
from maix import camera, display, app, image, time, nn

# ===== 红绿灯阈值（LAB）=====
TH = {
    "RED":    [[15, 100, 35, 127, 15, 127]],
    "YELLOW": [[45, 100, -30, 35, 40, 127]],
    "GREEN":  [[15, 100, -128, -25, -25, 90]],
}
COL = {"RED": image.COLOR_RED, "YELLOW": image.COLOR_YELLOW, "GREEN": image.COLOR_GREEN}

# ===== 数字模型 =====
classifier = nn.Classifier(model="/root/models/332658/model_332658.mud")

# ===== 串口（给 STM32，/dev/serial0 = ttyS0）=====
try:
    uart_fd = os.open("/dev/serial0", os.O_RDWR | os.O_NONBLOCK)
except Exception:
    uart_fd = -1

def send(code):
    if uart_fd >= 0:
        try:
            os.write(uart_fd, bytes([0xAA, code, 0x55]))
        except Exception:
            pass

def main():
    cam = camera.Camera(640, 480)
    use_ui = "--ui" in sys.argv
    disp = display.Display() if use_ui else None
    frame = 0
    last_print = 0
    last_light = None
    last_digit = None

    while not app.need_exit():
        img = cam.read()
        frame += 1

        # 红绿灯
        light = None
        best_area = 0
        for name, th in TH.items():
            for b in img.find_blobs(th, area_threshold=800, merge=True):
                if b.area() > best_area:
                    best_area = b.area()
                    light = name

        # 数字（每 10 帧分类一次）
        digit = None
        prob = 0.0
        if frame % 10 == 0:
            res = classifier.classify(img)
            if res:
                idx, prob = res[0]
                digit = classifier.labels[idx]

        # 串口发送（变化时发）
        if light and light != last_light:
            send({"RED": 0x01, "YELLOW": 0x02, "GREEN": 0x03}[light])
            last_light = light
        if digit and digit != last_digit:
            send(0x20 + int(digit))
            last_digit = digit

        # 界面
        if use_ui and disp is not None:
            if light:
                img.draw_string(4, 4, "LIGHT " + light, color=COL[light], scale=1.3)
            if digit:
                img.draw_string(4, 34, "DIGIT %s %.2f" % (digit, prob), color=image.COLOR_GREEN, scale=1.3)
            disp.show(img)

        # 打印（每秒一次）
        now = time.ticks_ms()
        if now - last_print >= 1000:
            last_print = now
            print("LIGHT %s  DIGIT %s  prob %.2f" % (light, digit, prob), flush=True)

main()
