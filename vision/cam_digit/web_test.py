# web_test.py - MaixCAM 识别测试网页
# 实时画面 + 拍照识别（5 帧投票 + ROI 放大）+ LAB 取色
# 运行: python3 /root/web_test.py   浏览器打开 http://<相机IP>:8080
import json
import math
import os
import socket
import sys
import threading
import time as pytime
from urllib.parse import parse_qs, urlparse

import decide
import serial6
import signlock
from maix import camera, image, nn

MODEL = os.environ.get("MODEL", "/root/models/334921/model_334921.mud")
TH = {
    "RED":    [[15, 100, 35, 127, 15, 127]],
    "YELLOW": [[45, 100, -30, 35, 40, 127]],
    "GREEN":  [[15, 100, -128, -25, -25, 90]],
}
# 点阵数字的白色/黄色灯点
TH_BRIGHT = [[75, 100, -15, 15, -15, 15], [75, 100, -10, 25, 15, 60]]

classifier = None
try:
    classifier = nn.Classifier(model=MODEL)
    print("model loaded:", classifier.labels, flush=True)
except Exception as exc:
    print("model load failed:", exc, flush=True)

CAM_FPS = int(os.environ.get("CAM_FPS", "30"))   # 实测降到 10/15 对温度没帮助（76.6 vs 76.6），保持 30
CROP_VIEW = os.environ.get("CROP_VIEW", "0") == "1"  # 裁剪第二意见：离线实测比整帧差，默认关
cam = camera.Camera(640, 480, fps=CAM_FPS)
cam.skip_frames(15)
if classifier is not None:
    try:
        classifier.classify(cam.read(), fit=image.Fit.FIT_FILL)
    except Exception:
        pass

cam_lock = threading.Lock()
run_lock = threading.Lock()
img_lock = threading.Lock()
enc_lock = threading.Lock()
nn_lock = threading.Lock()
last_bgr = [None]
last_jpg = [b""]      # 预览小图，给 /snap 秒回
last_shot = [b""]     # 拍照识别的大图，给 /last.jpg

TH_ROOT = "/root/dataset"

# ===== 串口（给电控 STM32）：6 字节定长帧，115200 8N1 =====
# 帧：AA 55 | 长度(01) | 命令 | 数据 | CRC8
#   命令 0x22 = 红绿灯，数据 00 无灯 / 01 红 / 02 绿 / 03 黄
#   命令 0x23 = 路线(号码牌)，数据 01/02/03
#   CRC8 多项式 0x07、初值 0x00，只算"长度 + 命令 + 数据"三字节，不含帧头
# 电控要求每 500ms 一帧，没有灯也要发 00（停发会被判成没数据），
# 所以这里改成心跳式发送：识别结果变了只更新待发值，发送由后台线程按节拍重复。
# 串口设备：默认 /dev/serial0（UART0/A16-A17）。队里新版接线走 A18/A19 时传到 ttyS1，
# 用 UART_DEV=/dev/ttyS1 python3 web_test.py 覆盖即可，不用改代码。
# ttyS0 上还挂着 MaixVision 的 Maix Comm Protocol，调试时同时开会串字节（CRC 全错）。
SERIAL_DEV = os.environ.get("UART_DEV", "/dev/serial0")
SERIAL_PERIOD = 0.5
CMD_LIGHT = serial6.CMD_LIGHT
CMD_ROUTE = serial6.CMD_ROUTE
LIGHT_FRAME = serial6.LIGHT_FRAME
ROUTE_FRAME = serial6.ROUTE_FRAME
build_frame = serial6.build_frame      # 帧拼装和 CRC 在 serial6.py，电脑上单测过
LIGHT_MIN_AREA = 800
uart_fd = -1
try:
    uart_fd = os.open(SERIAL_DEV, os.O_RDWR | os.O_NONBLOCK)
    print("serial open ok:", SERIAL_DEV, flush=True)
except Exception as exc:
    print("serial open failed:", SERIAL_DEV, exc, flush=True)

serial_stat = {"sent": 0, "last": None, "last_ms": 0, "error": None}
serial_now = {"light": 0x00, "route": 0x00}   # 当前该发的值


def send(cmd, data, what=""):
    """发一帧，失败绝不抛异常（不能因为串口把识别搞挂）。整帧一次写完，不拆两次。"""
    if uart_fd < 0:
        return
    frame = build_frame(cmd, data)
    try:
        os.write(uart_fd, frame)
        serial_stat["sent"] += 1
        serial_stat["last"] = frame.hex().upper()
        serial_stat["last_ms"] = int(pytime.time() * 1000)
        if what:
            print("SERIAL %s  %s" % (frame.hex().upper(), what), flush=True)
    except Exception as exc:
        serial_stat["error"] = str(exc)
        print("serial write error:", exc, flush=True)


def serial_heartbeat():
    """电控按 500ms 收帧：灯和路线各发一帧，值没变也重复发。"""
    while True:
        pytime.sleep(SERIAL_PERIOD)
        send(CMD_LIGHT, serial_now["light"], "light")
        send(CMD_ROUTE, serial_now["route"], "route")


# 拒识 / 迟滞 / 最小驻留 / 多视角一致性全交给 decide.Decider（纯逻辑，电脑上单测过）
DEC = decide.Decider()

# 难例挖掘：置信度低于 HARD_PROB 的帧自动存下来，补拍时对着这些拍最有用
HARD_DIR = "/root/hard"
HARD_PROB = 0.45        # 只有真没把握（<0.45）或两路打架才存难例，否则同一个画面会存几百张
HARD_MIN_GAP = 5.0      # 最多每 5 秒存一张，别把 flash 写爆
HARD_MAX = 300          # 上限
hard_stat = {"saved": 0, "dir": HARD_DIR, "last": 0.0}


def apply_light(light, lights):
    """识别结果只更新"待发值"，真正发送交给 serial_heartbeat 定时发。"""
    area = (lights.get(light, {}).get("area", 0) or 0) if light else 0
    if DEC.feed_light(light, area, pytime.time()):
        serial_now["light"] = LIGHT_FRAME.get(light, 0x00)


def apply_digit(top, digit, agree=True):
    prob = top[0]["prob"] if top else 0.0
    if DEC.feed_digit(digit, prob, agree, pytime.time()):
        serial_now["route"] = ROUTE_FRAME.get(str(DEC.digit), 0x00)


def apply_result(res):
    apply_light(res.get("light"), res.get("lights") or {})
    if res.get("gated"):
        return    # 空场景：数字一帧都不发
    apply_digit(res.get("top") or [], res.get("digit"), res.get("agree", True))


# 空场景闸门：没有点阵结构就一个数字都不发。
# 实测依据（/root/dataset 真实牌面 vs 对着白墙/桌面的糊片）：
#   真牌面：dots 7~40、sim 2~27（sim = 大小相近的亮斑数）
#   空场景：dots 0（整片亮墙会被"大块"规则过滤掉，不算点）
GATE_MIN_DOTS = 4      # 至少 4 个亮斑
GATE_MIN_SIM = 2       # 其中至少 2 个大小相近
GATE_BIG_RATIO = 0.02  # 单块亮区超过全幅 2% 就算背景，不算点
GATE_BIG_SIDE = 0.35   # 单块边长超过 35% 全宽同理
gate_stat = {"gated": 0, "scene": None}
lock_stat = {"dots": 0, "box": None}   # 灯牌锁定状态（/serial 里能看到）
last_lock = None                       # 最近一次锁定的正方形框，用于在预览图上画框


def scene_gate(img):
    """返回 (ok, info)。点阵数字 = 一堆大小相近的小亮斑；白墙/糊片 = 一个都没有。"""
    W, H = img.width(), img.height()
    try:
        blobs = img.find_blobs(TH_BRIGHT, area_threshold=10, merge=False)
    except Exception as exc:
        return True, {"dots": -1, "err": str(exc)}
    areas = []
    for b in blobs:
        try:
            a = b.area()
            bw, bh = b.rect()[2], b.rect()[3]
        except Exception:
            continue
        if a < 10:
            continue
        if a > GATE_BIG_RATIO * W * H or max(bw, bh) > GATE_BIG_SIDE * W:
            continue
        areas.append(a)
    n = len(areas)
    if not n:
        return False, {"dots": 0, "sim": 0}
    areas.sort()
    med = areas[n // 2]
    sim = sum(1 for a in areas if med * 0.25 <= a <= med * 4)
    return (n >= GATE_MIN_DOTS and sim >= GATE_MIN_SIM), {"dots": n, "sim": sim, "med": med}


def maybe_save_hard(img, label, prob, agree=True):
    """只在真的拿不准时存：置信度低 或 整帧/裁剪两路结果打架。"""
    if classifier is None:
        return
    if agree and prob >= HARD_PROB:
        return
    now = pytime.time()
    if now - hard_stat["last"] < HARD_MIN_GAP or hard_stat["saved"] >= HARD_MAX:
        return
    hard_stat["last"] = now
    try:
        os.makedirs(HARD_DIR, exist_ok=True)
        fn = "%s/%d_%s_%.2f.jpg" % (HARD_DIR, int(now), label or "x", prob)
        img.save(fn)
        hard_stat["saved"] += 1
        print("HARD saved:", fn, flush=True)
    except Exception as exc:
        print("hard save failed:", exc, flush=True)


def top_of(target, fit=None):
    # 三个坑，都实测过：
    # 1) classify 返回的是**上一次**推理的结果（一次滞后！实测按 1,2,3,1,2,3 喂图，
    #    第一张给全 0，之后每张都给上一张的答案）→ 必须连调两次，取第二次；
    # 2) classify 不是线程安全的，常驻循环和 /capture 同时推理会互相踩 → 全局锁；
    # 3) 同一张 Image 连续 classify 两次结果会变（第二次内部格式已被改过），所以喂副本。
    if fit is None:
        fit = image.Fit.FIT_FILL
    with nn_lock:
        im = target.copy()
        classifier.classify(im, softmax=False, fit=fit)
        logits = classifier.classify(im, softmax=False, fit=fit)
        if not logits:
            return [], None, 0.0
        top = []
        for idx, p in sorted(softmax_probs(logits), key=lambda t: t[1], reverse=True)[:3]:
            if 0 <= idx < len(classifier.labels):
                top.append({"label": str(classifier.labels[idx]), "prob": round(p, 4)})
    label = top[0]["label"] if top else None
    prob = top[0]["prob"] if top else 0.0
    return top, label, prob


def find_bright_box(img, outer=None):
    """亮点提取 + 归一化裁剪：数字是点阵发光体，把亮斑的外接框收紧再喂模型，
    板和相机的距离、数字在画面里的位置就被归一化掉了。
    这是专门对"3 判成 2、置信度只有 0.55~0.8"这一刀。"""
    ox = oy = 0
    region = img
    if outer is not None:
        bx, by, bs = outer[0], outer[1], outer[2]
        try:
            region = img.crop(bx, by, bs, bs)
            ox, oy = bx, by
        except Exception:
            region = img
            ox = oy = 0
    try:
        blobs = region.find_blobs(TH_BRIGHT, area_threshold=12, merge=True)
    except Exception:
        return None
    if not blobs:
        return None
    x0 = y0 = 10 ** 9
    x1 = y1 = -1
    for b in blobs:
        bx, by, bw, bh = b.rect()
        if bw * bh < 12:
            continue
        x0, y0 = min(x0, bx), min(y0, by)
        x1, y1 = max(x1, bx + bw), max(y1, by + bh)
    if x1 <= x0 or y1 <= y0:
        return None
    bw, bh = x1 - x0, y1 - y0
    if bw < 16 or bh < 16:          # 太小，八成是噪点
        return None
    if bw * bh > 0.55 * img.width() * img.height():   # 太大，八成把背景灯当数字了
        return None
    pad = int(max(bw, bh) * 0.18)
    bx = max(0, ox + x0 - pad)
    by = max(0, oy + y0 - pad)
    bwd = min(img.width() - bx, bw + pad * 2)
    bht = min(img.height() - by, bh + pad * 2)
    if bwd < 16 or bht < 16:
        return None
    return (bx, by, bwd, bht)


def crop_by_box(img, box):
    try:
        return img.crop(box[0], box[1], box[2], box[3])
    except Exception:
        return None


def two_view_top(img, allow_roi=True):
    """先把灯牌"锁定 + 等比放大"，再拿放大图去推理；整帧那路只用来做一致性参考。

    实测（10 张已知真值样本）：
      · 整帧直接判：牌只占几十像素，2 会被判成 1/3，框偏几像素答案就跳；
      · 先按点阵锁定灯牌、正方形裁切、FIT_CONTAIN 等比喂进去，牌面占满输入，
        形状不被拉伸（正方形取正方形，没有变形）。
    锁定用 signlock.detect()：找等距亮点 -> 聚类取最大簇 -> 外接框扩 1.3 倍取正方形。
    找不到灯牌（空场景/没有点阵）就退回整帧，交给场景闸门去拦。
    """
    global last_lock
    if classifier is None:
        return [], None, 0.0, True
    box = None
    if allow_roi:
        try:
            box, info = signlock.detect(img)
            lock_stat["dots"] = info.get("dots", 0)
            lock_stat["box"] = box
        except Exception:
            box = None
    if box is None:
        last_lock = None
        try:
            top_a, lab_a, p_a = top_of(img)
        except Exception:
            return [], None, 0.0, True
        return top_a, lab_a, p_a, True
    sub = img.crop(box[0], box[1], box[2], box[2])
    if sub is None:
        return [], None, 0.0, True
    last_lock = box
    try:
        top_b, lab_b, p_b = top_of(sub, image.Fit.FIT_CONTAIN)
    except Exception:
        return [], None, 0.0, True
    if not lab_b:
        return [], None, 0.0, True
    # 整帧只作参照：锁定图的判断才是准的（放大后牌面占满输入）
    try:
        _ta, lab_a, p_a = top_of(img)
    except Exception:
        lab_a, p_a = lab_b, p_b
    return top_b, lab_b, p_b, (lab_a == lab_b)


def digit_once(img):
    """单帧数字推理（常驻循环用）。5 帧投票靠时间累积，不需要一次抓 5 帧，
    一次抓 5 帧会让循环卡 400ms，网页就一顿一顿的。"""
    top, digit, prob, agree = two_view_top(img)
    return top, digit, prob, agree


def lights_of(small, full_w=None, full_h=None):
    """在半分辨率图上找色：640x480 扫 3 遍要 48ms，320x240 只要 13ms，面积够用。
    返回的面积/坐标都乘回全分辨率口径，对调用方无感。"""
    sw, sh = small.width(), small.height()
    sx = (full_w or sw) / float(sw)
    sy = (full_h or sh) / float(sh)
    lights = {}
    for name, th in TH.items():
        best, rect = 0, None
        try:
            for b in small.find_blobs(th, area_threshold=int(LIGHT_MIN_AREA / (sx * sy)), merge=True):
                if b.area() > best:
                    best = int(b.area())
                    x, y, w, h = b.rect()
                    rect = [int(x * sx), int(y * sy), int(w * sx), int(h * sy)]
        except Exception:
            pass
        lights[name] = {"area": int(best * sx * sy), "rect": rect}
    light = None
    if max(v["area"] for v in lights.values()) > 0:
        light = max(lights, key=lambda k: lights[k]["area"])
    return light, lights


def grab():
    with cam_lock:
        for _ in range(10):
            im = cam.read()
            if im is not None:
                try:
                    return im.copy()
                except Exception:
                    return im
            pytime.sleep(0.02)
    raise RuntimeError("camera read failed")


def read_temp():
    """SoC 温度（摄氏度），读不到就返回 None。"""
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return round(int(f.read().strip()) / 1000.0, 1)
    except Exception:
        return None


def counts():
    out = {}
    for d in ("1", "2", "3"):
        try:
            out[d] = len([x for x in os.listdir(TH_ROOT) if x.startswith(d + "_")])
        except Exception:
            out[d] = 0
    return out


def jpeg_bytes(img, quality=80):
    # 实测：写文件再读回来 640x480 要 115ms，MaixPy 直接编码成 JPEG 只要 17ms
    try:
        return bytes(img.to_jpeg(quality=quality).to_bytes())
    except Exception:
        pass
    with enc_lock:
        try:
            img.save("/tmp/.frame.jpg")
            with open("/tmp/.frame.jpg", "rb") as f:
                return f.read()
        except Exception:
            return b""


def preview_jpeg(img):
    """预览用：缩到 320x240 再编码，编码便宜，循环才转得快。
    如果刚锁到了灯牌，就在预览上画个框，看得到"它在看哪儿"。"""
    try:
        small = img.resize(320, 240)
    except Exception:
        small = img
    box = last_lock
    if box:
        try:
            k = small.width() / float(img.width())
            x = int(box[0] * k)
            y = int(box[1] * k)
            s = int(box[2] * k)
            small.draw_rect(x, y, s, s, image.COLOR_GREEN, 2)
        except Exception:
            pass
    return jpeg_bytes(small, 55)


def rgb_to_lab(r, g, b):
    def inv(c):
        c = c / 255.0
        return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4
    r, g, b = inv(r), inv(g), inv(b)
    x = (r * 0.4124 + g * 0.3576 + b * 0.1805) / 0.95047
    y = r * 0.2126 + g * 0.7152 + b * 0.0722
    z = (r * 0.0193 + g * 0.1192 + b * 0.9505) / 1.08883

    def f(t):
        return t ** (1.0 / 3.0) if t > 0.008856 else 7.787 * t + 16.0 / 116.0
    fx, fy, fz = f(x), f(y), f(z)
    return 116 * fy - 16, 500 * (fx - fy), 200 * (fy - fz)


def softmax_probs(logits):
    mx = max(float(v) for _, v in logits)
    exps = [(int(i), math.exp(float(v) - mx)) for i, v in logits]
    total = sum(e for _, e in exps) or 1.0
    return [(i, e / total) for i, e in exps]


def square_box(img, x, y, w, h, margin):
    side = int(max(w, h) * margin)
    side = min(max(side, 32), min(img.width(), img.height()))
    cx, cy = x + w // 2, y + h // 2
    x0 = max(0, min(img.width() - side, cx - side // 2))
    y0 = max(0, min(img.height() - side, cy - side // 2))
    return (x0, y0, side)


def find_roi_box(img):
    """距离自适应：近处用整帧，远处裁红板放大。
    训练图都是整帧的近距离画面，近处再裁反而错；远处不裁数字太小。
    实测 7 张关键样本：近处 1/2/3 整帧全对；远处（1_35/2_120/3_130）裁红板全对。"""
    try:
        reds = img.find_blobs(TH["RED"], area_threshold=300, merge=True)
    except Exception:
        reds = []
    if not reds:
        return None
    b = max(reds, key=lambda z: z.area())
    x, y, w, h = b.rect()
    if w < 20 or h < 20:
        return None
    if max(w, h) > 0.6 * min(img.width(), img.height()):
        return None
    return square_box(img, x, y, w, h, 1.2)


def analyze(use_roi=True):
    t0 = pytime.time()
    last = None
    box = None
    acc = {}
    n_fr = 0
    agree_n = 0
    for i in range(5):
        img = grab()
        if i == 0:
            last = img
            box = find_roi_box(img) if use_roi else None
        if classifier is None:
            continue
        top_f, _lab, _p, ag_f = two_view_top(img, use_roi)
        if not top_f:
            continue
        n_fr += 1
        if ag_f:
            agree_n += 1
        for t in top_f:
            acc[t["label"]] = acc.get(t["label"], 0.0) + t["prob"]

    top = []
    if acc and n_fr:
        for label, p in sorted(acc.items(), key=lambda t: t[1], reverse=True)[:3]:
            top.append({"label": label, "prob": round(p / n_fr, 4)})
    agree = (agree_n >= max(1, n_fr - 1)) if n_fr else True

    bgr = last
    try:
        small = last.resize(320, 240)
    except Exception:
        small = last
    light, lights = lights_of(small, last.width(), last.height())
    g_ok, scene = scene_gate(last)
    gate_stat["scene"] = scene
    auto_state["scene"] = scene
    if not g_ok:
        gate_stat["gated"] += 1

    return {
        "digit": top[0]["label"] if (top and g_ok) else None,
        "top": top,
        "lights": lights,
        "light": light,
        "agree": agree,
        "gated": not g_ok,
        "scene": scene,
        "ms": int((pytime.time() - t0) * 1000),
        "roi": box is not None,
        "frames": n_fr,
        "counts": counts(),
    }, bgr


def http(conn, code, ctype, body):
    if isinstance(body, str):
        body = body.encode()
    head = ("HTTP/1.1 %d OK\r\nContent-Type: %s\r\nContent-Length: %d\r\n"
            "Cache-Control: no-store\r\nConnection: close\r\n\r\n" % (code, ctype, len(body)))
    conn.sendall(head.encode() + body)


def json_resp(conn, obj):
    http(conn, 200, "application/json; charset=utf-8", json.dumps(obj, ensure_ascii=False))


PAGE = """<!DOCTYPE html>
<html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MaixCAM 识别测试</title>
<style>
 body{margin:0;background:#12141a;color:#e8e8e8;font-family:system-ui,sans-serif}
 header{padding:10px 16px;background:#1b1e26;display:flex;gap:10px;align-items:center;flex-wrap:wrap}
 h1{font-size:16px;margin:0 10px 0 0}
 button{cursor:pointer;border:0;border-radius:8px;padding:9px 14px;font-size:14px;background:#2f3542;color:#e8e8e8}
 button.primary{background:#2a9d8f;color:#fff}
 .wrap{display:flex;gap:16px;padding:16px;flex-wrap:wrap}
 .left{flex:1 1 640px;min-width:300px}
 .right{flex:0 0 330px;min-width:260px}
 img#live{width:100%;max-width:640px;border-radius:10px;background:#000}
 .card{background:#1b1e26;border-radius:12px;padding:14px;margin-bottom:12px}
 .big{font-size:52px;font-weight:700;color:#4ade80;line-height:1.1}
 .muted{color:#8b93a7;font-size:13px}
 .row{display:flex;justify-content:space-between;font-size:13px;margin-top:4px}
 .bar{height:9px;background:#2f3542;border-radius:6px;overflow:hidden;margin:3px 0 7px}
 .bar>i{display:block;height:100%;background:#4ade80}
 #shot{width:100%;border-radius:10px;cursor:crosshair;margin-top:6px}
 .probe{font-family:Consolas,monospace;font-size:12px;color:#9ad1ff;margin-top:6px}
</style></head><body>
<header>
 <h1>MaixCAM 识别测试</h1>
 <button class="primary" onclick="snap()">拍照识别</button>
 <button id="autoBtn" onclick="toggleAuto()">自动识别：关</button>
 <label class="muted"><input type="checkbox" id="roi"> ROI 放大（默认关）</label>
 <button onclick="save(1)">存为 1</button>
 <button onclick="save(2)">存为 2</button>
 <button onclick="save(3)">存为 3</button>
 <span class="muted" id="stat">就绪</span>
</header>
<div class="wrap">
 <div class="left">
  <img id="live" src="/snap" alt="画面加载中">
  <div class="card" style="margin-top:12px">
   <div class="muted">最近一次识别画面（点图取 LAB）</div>
   <img id="shot" src="/last.jpg">
   <div class="probe" id="probe">点一下画面取该点颜色</div>
  </div>
 </div>
 <div class="right">
  <div class="card">
   <div class="muted">数字</div><div class="big" id="digit">-</div>
   <div id="top3"></div><div class="muted" id="cost"></div>
  </div>
  <div class="card">
   <div class="muted">红绿灯（面积）</div><div id="lights"></div>
   <div class="muted" id="lightBest"></div>
  </div>
  <div class="card"><div class="muted">数据集</div><div class="muted" id="counts">-</div></div>
 </div>
</div>
<script>
let auto=false, timer=null, busy=false;
const $=id=>document.getElementById(id);
setInterval(()=>{ if(!document.hidden) $("live").src="/snap?t="+Date.now(); }, 150);
let tick=0;
setInterval(async()=>{ if(document.hidden || ++tick%8) return;
  try{ const s=await(await fetch("/serial",{cache:"no-store"})).json();
    const sc=s.scene||{};
    const flags=(s.gated?" · 空场景拦截":"")+(sc.dots!==undefined?" · 亮点 "+sc.dots:"")+(s.agree===false?" · 两路不一致":"")+(s.prob!==null&&s.prob!==undefined?" · "+s.prob.toFixed(2):"");
    $("stat").textContent=`已发 ${s.sent} 帧 · 拒识 ${s.rejected} · 空场景 ${s.gated} · 难例 ${s.hard}${flags}`;
  }catch(e){}
},400);
function render(r){
  const p = r.top.length ? r.top[0].prob : 0;
  $("digit").textContent = r.top.length ? r.top[0].label + (p<0.65?"?":"") : "-";
  $("digit").style.color = p<0.65 ? "#f4a261" : "#4ade80";
  $("top3").innerHTML = r.top.map(t=>`<div class="row"><span>${t.label}</span><span>${(t.prob*100).toFixed(1)}%</span></div><div class="bar"><i style="width:${Math.min(100,t.prob*100)}%"></i></div>`).join("");
  const names=[["RED","红"],["YELLOW","黄"],["GREEN","绿"]];
  $("lights").innerHTML = names.map(([k,c])=>{const a=r.lights[k].area;return `<div class="row"><span class="${a?"":"muted"}" style="${a?"color:#f4a261;font-weight:600":""}">${c} ${k}</span><span>${a}</span></div>`;}).join("");
  $("lightBest").textContent = r.light ? "当前判定："+r.light : "当前：无";
  $("cost").textContent = "耗时 "+r.ms+" ms · "+r.frames+" 帧"+(r.roi?" · ROI":"")+(r.gated?" · 空场景，未发送":"");
  $("counts").textContent = "1:"+r.counts["1"]+"  2:"+r.counts["2"]+"  3:"+r.counts["3"];
}
async function snap(){
  if(busy) return; busy=true; $("stat").textContent="识别中…";
  try{
    const r=await(await fetch("/capture?roi="+($("roi").checked?1:0),{cache:"no-store"})).json();
    render(r); $("shot").src="/last.jpg?t="+Date.now(); $("stat").textContent="完成";
  }catch(e){$("stat").textContent="请求失败";}
  busy=false;
}
function toggleAuto(){
  auto=!auto; $("autoBtn").textContent="自动识别："+(auto?"开":"关");
  if(auto&&!timer) timer=setInterval(snap,2000);
  if(!auto&&timer){clearInterval(timer);timer=null;}
}
async function save(n){
  const r=await(await fetch("/save?label="+n,{cache:"no-store"})).json();
  $("counts").textContent="1:"+r.counts["1"]+"  2:"+r.counts["2"]+"  3:"+r.counts["3"];
  $("stat").textContent="已存为 "+n;
}
$("shot").addEventListener("click",async ev=>{
  const im=ev.target, r=im.getBoundingClientRect();
  const x=Math.round((ev.clientX-r.left)*640/r.width), y=Math.round((ev.clientY-r.top)*480/r.height);
  const q=await(await fetch(`/probe?x=${x}&y=${y}`)).json();
  $("probe").textContent = q.error ? ("取色不可用："+q.error) : `x=${x} y=${y} RGB=(${q.rgb.join(",")}) LAB=(${q.lab.join(",")})`;
});
</script></body></html>
"""


def handle(conn):
    try:
        req = conn.recv(4096).decode("utf-8", "ignore")
        if not req:
            return
        parts = req.split("\r\n", 1)[0].split(" ")
        if len(parts) < 2:
            return
        url = urlparse(parts[1])
        path, q = url.path, parse_qs(url.query)

        if path == "/":
            http(conn, 200, "text/html; charset=utf-8", PAGE)
        elif path == "/favicon.ico":
            http(conn, 204, "text/plain", "")
        elif path == "/stream":
            # MJPEG 长连接在 128MB 板子上容易把内存/相机锁拖死，改成页面轮询 /snap
            http(conn, 410, "text/plain", "stream disabled, use /snap polling")
        elif path == "/snap":
            # 直接回常驻循环缓存的那一帧，不再抢相机（否则网页会被识别循环拖成一帧一帧）
            last_view[0] = pytime.time()
            with img_lock:
                data = last_jpg[0]
            if not data:
                data = jpeg_bytes(grab(), 70)
            http(conn, 200, "image/jpeg", data)
        elif path == "/capture":
            use_roi = q.get("roi", ["0"])[0] != "0"
            # 相机读帧卡死时不能无限等锁，否则整个页面跟着冻住
            if not run_lock.acquire(timeout=10):
                json_resp(conn, {"error": "busy: camera read stuck, try again", "busy": True})
                return
            try:
                try:
                    result, bgr = analyze(use_roi)
                except Exception as exc:
                    # 读帧失败也要回一个能看的 JSON，不能让连接裸断（页面会卡死）
                    json_resp(conn, {"error": "camera: %s" % exc, "digit": None,
                                     "top": [], "lights": {}, "light": None, "ms": 0})
                    return
                with img_lock:
                    last_bgr[0] = bgr
                    last_shot[0] = jpeg_bytes(bgr, 75)
            finally:
                run_lock.release()
            apply_result(result)
            json_resp(conn, result)
        elif path == "/views":
            # 诊断用：同一帧上跑三路（整帧 / 红板ROI / 亮点归一化），比较谁更自信
            try:
                img = grab()
                roi = find_roi_box(img)
                bright = find_bright_box(img)
                bright_in_roi = find_bright_box(img, roi)
                out = {"roi_box": roi, "bright_box": bright, "bright_in_roi": bright_in_roi, "views": {}}
                for name, box in (("full", None), ("roi", roi), ("bright", bright),
                                  ("bright_roi", bright_in_roi)):
                    target = img if box is None else crop_by_box(img, box)
                    if target is None:
                        continue
                    top, lab, prob = top_of(target)
                    out["views"][name] = {"label": lab, "prob": round(prob, 4), "top": top}
                json_resp(conn, out)
            except Exception as exc:
                json_resp(conn, {"error": str(exc)})
        elif path == "/serial":
            json_resp(conn, {"dev": SERIAL_DEV, "open": uart_fd >= 0,
                             "sent": serial_stat["sent"], "last": serial_stat["last"],
                             "frame_light": build_frame(CMD_LIGHT, serial_now["light"]).hex().upper(),
                             "frame_route": build_frame(CMD_ROUTE, serial_now["route"]).hex().upper(),
                             "period_ms": int(SERIAL_PERIOD * 1000),
                             "loops": auto_state["loops"], "digits": auto_state.get("digits", 0),
                             "error": serial_stat["error"],
                             "light": DEC.light, "digit": DEC.digit,
                             "rejected": DEC.rejected,
                             "gated": gate_stat["gated"],
                             "scene": gate_stat["scene"],
                             "agree": auto_state.get("agree"),
                             "prob": auto_state.get("prob"),
                             "hard": hard_stat["saved"],
                             "lock": {"dots": lock_stat.get("dots", 0), "box": lock_stat.get("box")},
                             "temp": read_temp()})
        elif path == "/last.jpg":
            with img_lock:
                data = last_shot[0]
            if data:
                http(conn, 200, "image/jpeg", data)
            else:
                http(conn, 404, "text/plain", "no capture")
        elif path == "/probe":
            try:
                x = int(q.get("x", ["0"])[0])
                y = int(q.get("y", ["0"])[0])
                with img_lock:
                    bgr = last_bgr[0]
                if bgr is None:
                    bgr = grab()
                x = max(0, min(bgr.width() - 1, x))
                y = max(0, min(bgr.height() - 1, y))
                r, g, b = [int(v) for v in bgr.get_pixel(x, y)]
                lab = rgb_to_lab(r, g, b)
                json_resp(conn, {"rgb": [r, g, b],
                                 "lab": [round(float(lab[0]), 1), int(lab[1]), int(lab[2])]})
            except Exception as exc:
                json_resp(conn, {"error": str(exc)})
        elif path == "/save":
            label = q.get("label", ["1"])[0]
            os.makedirs(TH_ROOT, exist_ok=True)
            n = len([x for x in os.listdir(TH_ROOT) if x.startswith(label + "_")])
            path_out = "%s/%s_%d.jpg" % (TH_ROOT, label, n)
            ok = False
            try:
                grab().save(path_out)
                ok = os.path.getsize(path_out) > 0
            except Exception as exc:
                print("save error:", exc, flush=True)
            json_resp(conn, {"saved": ok, "counts": counts()})
        else:
            http(conn, 404, "text/plain", "not found")
    except Exception as exc:
        print("handle error:", exc, flush=True)
    finally:
        try:
            conn.close()
        except Exception:
            pass


auto_stop = threading.Event()
auto_state = {"frames": 0, "loops": 0, "jpeg_age": 0.0}


AUTO_DIGIT_EVERY = 4      # 每 4 圈做一次数字推理（整帧+裁剪两路，约 13ms）
AUTO_TARGET_DT = 0.20     # 没人看网页时一圈 200ms（5Hz）：够识别，CPU 直接砍一半
AUTO_FAST_DT = 0.10       # 有人看网页时 10Hz，画面才顺
last_view = [0.0]         # 最近一次有人拉 /snap 的时间（用来决定要不要编码预览）


def auto_loop():
    """设备端常驻识别：红绿灯每圈都看，数字隔几圈看一次，变了才发串口。
    没人看网页时不编码 JPEG —— 编码是这台机器上最贵的活（115ms/张）。"""
    print("AUTO loop start", flush=True)
    n = 0
    while not auto_stop.is_set():
        t0 = pytime.time()
        n += 1
        try:
            img = grab()
            try:
                small = img.resize(320, 240)
            except Exception:
                small = img
            watching = (t0 - last_view[0]) < 2.0
            if watching:
                with img_lock:
                    last_bgr[0] = img
                    last_jpg[0] = jpeg_bytes(small, 55)
            light, lights = lights_of(small, img.width(), img.height())
            apply_light(light, lights)
            auto_state["loops"] += 1
            if n % AUTO_DIGIT_EVERY == 0:
                top, digit, prob, agree = digit_once(img)
                ok, scene = scene_gate(img)
                gate_stat["scene"] = scene
                auto_state["scene"] = scene
                if ok:
                    apply_digit(top, digit, agree)
                else:
                    # 画面里没有点阵结构：保持上一次状态，一帧都不发，也不会把 Decider 喂脏
                    gate_stat["gated"] += 1
                maybe_save_hard(img, digit, prob, agree and ok)
                auto_state["digits"] = auto_state.get("digits", 0) + 1
                auto_state["agree"] = agree
                auto_state["prob"] = prob
        except Exception as exc:
            print("auto error:", exc, flush=True)
            pytime.sleep(0.5)
        target = AUTO_FAST_DT if (pytime.time() - last_view[0]) < 2.0 else AUTO_TARGET_DT
        dt = pytime.time() - t0
        if dt < target:
            pytime.sleep(target - dt)


srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 8080))
srv.listen(16)
print("WEB ready on :8080", flush=True)
if "--no-auto" not in sys.argv:
    threading.Thread(target=auto_loop, daemon=True).start()
    threading.Thread(target=serial_heartbeat, daemon=True).start()
    print("SERIAL heartbeat on, %dms per frame" % int(SERIAL_PERIOD * 1000), flush=True)
while True:
    c, _ = srv.accept()
    threading.Thread(target=handle, args=(c,), daemon=True).start()
