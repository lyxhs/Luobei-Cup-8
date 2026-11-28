# ============================================================
#  MaixCAM 红绿灯识别 + 芯片温度预警（Python / MaixPy 版）
#
#  说明：
#    - 这是已经在这台 MaixCAM 上实测跑通的版本
#    - 运行方式：MaixVision 里点运行，或 SSH 进去 python 运行
#    - 温度部分可单独关闭，不影响识别
# ============================================================

from maix import camera, display, app, image, time

# ===== 温度预警：开关 + 阈值（整块可删，不影响下面） =====
ENABLE_TEMP = True          # 开关：True 开 / False 关
TEMP_LIMIT = 70.0           # 报警阈值 ℃
TEMP_PRINT_INTERVAL = 1000  # 日志打印间隔（毫秒），1000 = 每秒一条

_last_print_ms = 0          # 上次打印的时间戳


def check_temp(img):
    """读芯片温度，画到画面左上角，并按间隔打印日志"""
    global _last_print_ms

    if not ENABLE_TEMP:
        return

    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            t = int(f.read()) / 1000.0
    except Exception:
        return

    hot = t >= TEMP_LIMIT

    # 画到画面左上角（正常白字，过热红字）
    img.draw_string(4, 4, f"SoC {t:.0f}C" + ("  OVERHEAT!" if hot else ""),
                    color=image.COLOR_RED if hot else image.COLOR_WHITE, scale=1.3)

    # 日志输出：正常时每隔 TEMP_PRINT_INTERVAL 毫秒打一条，过热时立刻打
    now = time.ticks_ms()
    if hot or (now - _last_print_ms) >= TEMP_PRINT_INTERVAL:
        _last_print_ms = now
        print(f"[温度] SoC {t:.1f}C" + ("  >>>过热" if hot else ""))


# ===== 原项目：红绿灯识别 =====
cam = camera.Camera(640, 480)
disp = display.Display()

# LAB 阈值: [Lmin, Lmax, Amin, Amax, Bmin, Bmax]
TH = {
    "RED":    [[15, 100, 35, 127, 15, 127]],
    "YELLOW": [[45, 100, -30, 35, 40, 127]],
    "GREEN":  [[15, 100, -128, -25, -25, 90]],
}
COL = {"RED": image.COLOR_RED, "YELLOW": image.COLOR_YELLOW, "GREEN": image.COLOR_GREEN}

while not app.need_exit():
    img = cam.read()
    check_temp(img)

    best_name, best = None, None
    for name, th in TH.items():
        for b in img.find_blobs(th, area_threshold=800, merge=True):
            if best is None or b.area() > best.area():
                best_name, best = name, b

    if best is not None:
        x, y, w, h = best.rect()
        img.draw_rect(x, y, w, h, color=COL[best_name], thickness=2)
        img.draw_string(x, y - 18 if y >= 18 else y + 2, best_name,
                        color=COL[best_name], scale=1.2)
        print("LIGHT", best_name, best.area())

    disp.show(img)
