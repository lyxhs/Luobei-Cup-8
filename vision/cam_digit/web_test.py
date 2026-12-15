# web_test.py - MaixCAM 数字牌 + 红绿灯 识别服务
# 跑: python3 /root/web_test.py    网页: http://<相机IP>:8080
import json
import math
import os
import socket
import sys
import threading
import time as pytime
from urllib.parse import parse_qs, urlparse

import decide
import detbox
import serial6
import signlock
from maix import camera, image, nn

MODEL = os.environ.get("MODEL", "/root/models/335236/model_335236.mud")
TH = {
    "RED":    [[15, 100, 35, 127, 15, 127]],
    "YELLOW": [[45, 100, -30, 35, 40, 127]],
    "GREEN":  [[15, 100, -128, -25, -25, 90]],
}
TH_BRIGHT = [[75, 100, -15, 15, -15, 15], [75, 100, -10, 25, 15, 60]]

classifier = None
try:
    classifier = nn.Classifier(model=MODEL)
    print("model loaded:", classifier.labels, flush=True)
except Exception as exc:
    print("model load failed:", exc, flush=True)

CAM_FPS = int(os.environ.get("CAM_FPS", "30"))
CROP_VIEW = os.environ.get("CROP_VIEW", "0") == "1"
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
last_bgr = None
last_jpg = b""
last_shot = b""
TH_ROOT = "/root/dataset"

# 串口给电控：AA 55 | 01 | CMD | DATA | CRC8，115200 8N1
# CMD 0x22 灯(00 无 / 01 红 / 02 绿 / 03 黄)，CMD 0x23 路线(01/02/03)
# 默认 /dev/serial0；接 A18/A19 用 UART_DEV=/dev/ttyS1 覆盖。ttyS0 与 MaixVision 共线会串字节。
SERIAL_DEV = os.environ.get("UART_DEV", "/dev/serial0")
SERIAL_PERIOD = 0.5
CMD_LIGHT = serial6.CMD_LIGHT
CMD_ROUTE = serial6.CMD_ROUTE
LIGHT_FRAME = serial6.LIGHT_FRAME
ROUTE_FRAME = serial6.ROUTE_FRAME
build_frame = serial6.build_frame
LIGHT_MIN_AREA = 800
def _uart_raw(fd, dev):
    """串口默认是终端模式：ECHO 会把电控发来的字节原样弹回去，必须设成 raw + 无回显。"""
    try:
        import termios
        a = termios.tcgetattr(fd)
        a[0] &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                  | termios.INLCR | termios.IGNCR | termios.ICRNL | termios.IXON | termios.IXOFF)
        a[1] &= ~termios.OPOST
        a[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
        a[2] |= termios.CS8 | termios.CREAD | termios.CLOCAL
        a[3] &= ~(termios.ECHO | termios.ECHONL | termios.ICANON | termios.ISIG | termios.IEXTEN)
        termios.tcsetattr(fd, termios.TCSANOW, a)
        print("serial raw ok:", dev, flush=True)
    except Exception as exc:
        print("serial raw failed:", exc, flush=True)
    try:
        os.system("stty -F %s 115200 raw -echo 2>/dev/null" % dev)
    except Exception:
        pass

uart_fd = -1
try:
    uart_fd = os.open(SERIAL_DEV, os.O_RDWR | os.O_NONBLOCK)
    _uart_raw(uart_fd, SERIAL_DEV)
    print("serial open ok:", SERIAL_DEV, flush=True)
except Exception as exc:
    print("serial open failed:", SERIAL_DEV, exc, flush=True)

serial_stat = {"sent": 0, "last": None, "last_ms": 0, "error": None}
serial_now = {"light": 0x00, "route": 0x00}

def send(cmd, data, what=""):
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
    while True:
        pytime.sleep(SERIAL_PERIOD)
        send(CMD_LIGHT, serial_now["light"], "light")
        send(CMD_ROUTE, serial_now["route"], "route")

DEC = decide.Decider()

HARD_DIR = "/root/hard"
HARD_PROB = 0.45
HARD_MIN_GAP = 5.0
HARD_MAX = 300
hard_stat = {"saved": 0, "dir": HARD_DIR, "last": 0.0}

def apply_light(light, lights):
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
        return
    apply_digit(res.get("top") or [], res.get("digit"), res.get("agree", True))


GATE_MIN_DOTS = 4
GATE_MIN_SIM = 2
GATE_BIG_RATIO = 0.02
GATE_BIG_SIDE = 0.35
# 牌在画面里太小不猜。
# 60 像素≈画面宽度十分之一，可按现场改 SIGN_MIN_W。
SIGN_MIN_W = int(os.environ.get("SIGN_MIN_W", "60"))
gate_stat = {"gated": 0, "scene": None}
lock_stat = {"dots": 0, "box": None, "w": 0, "how": "", "score": 0.0}
last_lock = None

def size_gate():
    # 锁到牌但太小 → 不猜
    w = lock_stat.get("w") or 0
    return (w < SIGN_MIN_W) if w > 0 else False, w

def scene_gate(img):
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
    # classify 有滞后：返回的是上一次的结果，第一张给全 0。所以要连调两次取第二次。
    # 它不是线程安全的，常驻循环和 /capture 同时用要加锁；而且会改传入图的格式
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
    if bw < 16 or bh < 16:
        return None
    if bw * bh > 0.55 * img.width() * img.height():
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
    global last_lock
    if classifier is None:
        return [], None, 0.0, True
    box = None
    if allow_roi:
        try:
            box, info = detbox.detect(img)
            lock_stat["dots"] = info.get("dots", 0)
            lock_stat["how"] = info.get("how", "")
            lock_stat["score"] = info.get("score", 0.0)
            lock_stat["box"] = box
            lock_stat["w"] = box[2] if box else 0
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
    try:
        _ta, lab_a, p_a = top_of(img)
    except Exception:
        lab_a, p_a = lab_b, p_b
    return top_b, lab_b, p_b, (lab_a == lab_b)

def digit_once(img):
    top, digit, prob, agree = two_view_top(img)
    return top, digit, prob, agree

def lights_of(small, full_w=None, full_h=None):
    # 半分辨率扫色：640x480 三色扫一遍 48ms，320x240 只要 13ms。面积乘回全幅口径。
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
    # 距离自适应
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
    too_small, sign_w = size_gate()
    if too_small:
        g_ok = False
    if (not g_ok) and lock_stat.get("how") == "yolo" and (lock_stat.get("score") or 0.0) >= 0.4:
        g_ok = True
    scene = dict(scene or {})
    scene["w"] = sign_w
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
        "small": too_small,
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
   <div class="muted">数字（最终结果，和串口一致）</div><div class="big" id="digit">-</div>
   <div class="muted" id="lastcap">本次拍照：-</div>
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
    const flags=(s.gated?" · "+(s.small?"牌太小，未发送":"空场景拦截"):"")+(sc.dots!==undefined?" · 亮点 "+sc.dots:"")+(sc.w?" · 牌宽 "+sc.w+"px":"")+(s.agree===false?" · 两路不一致":"")+(s.prob!==null&&s.prob!==undefined?" · "+s.prob.toFixed(2):"");
    // 大字只显示"已发出的最终值"（投票后的），跟串口帧同源；拍照结果放小字
    $("digit").textContent = s.digit || "-";
    $("digit").style.color = s.digit ? "#4ade80" : "#94a3b8";    $("stat").textContent=`已发 ${s.sent} 帧 · 拒识 ${s.rejected} · 空场景 ${s.gated} · 难例 ${s.hard}${flags}`;
  }catch(e){}
},400);
function render(r){
  const p = r.top.length ? r.top[0].prob : 0;
  $("lastcap").textContent = r.top.length ? "本次拍照：" + r.top[0].label + "（" + p.toFixed(2) + "）" : "本次拍照：-";
  $("top3").innerHTML = r.top.map(t=>`<div class="row"><span>${t.label}</span><span>${(t.prob*100).toFixed(1)}%</span></div><div class="bar"><i style="width:${Math.min(100,t.prob*100)}%"></i></div>`).join("");
  const names=[["RED","红"],["YELLOW","黄"],["GREEN","绿"]];
  $("lights").innerHTML = names.map(([k,c])=>{const a=r.lights[k].area;return `<div class="row"><span class="${a?"":"muted"}" style="${a?"color:#f4a261;font-weight:600":""}">${c} ${k}</span><span>${a}</span></div>`;}).join("");
  $("lightBest").textContent = r.light ? "当前判定："+r.light : "当前：无";
  $("cost").textContent = "耗时 "+r.ms+" ms · "+r.frames+" 帧"+(r.roi?" · ROI":"")+(r.gated?(r.small?" · 牌太小，未发送":" · 空场景，未发送"):"");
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
    global last_view, last_bgr, last_shot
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
            http(conn, 410, "text/plain", "stream disabled, use /snap polling")
        elif path == "/snap":
            # 回常驻循环缓存的帧
            last_view = pytime.time()
            with img_lock:
                data = last_jpg
            if not data:
                data = jpeg_bytes(grab(), 70)
            http(conn, 200, "image/jpeg", data)
        elif path == "/capture":
            use_roi = q.get("roi", ["0"])[0] != "0"
            if not run_lock.acquire(timeout=10):
                json_resp(conn, {"error": "busy: camera read stuck, try again", "busy": True})
                return
            try:
                try:
                    result, bgr = analyze(use_roi)
                except Exception as exc:
                    json_resp(conn, {"error": "camera: %s" % exc, "digit": None,
                                     "top": [], "lights": {}, "light": None, "ms": 0})
                    return
                with img_lock:
                    last_bgr = bgr
                    last_shot = jpeg_bytes(bgr, 75)
            finally:
                run_lock.release()
            apply_result(result)
            json_resp(conn, result)
        elif path == "/views":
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
                             "small": size_gate()[0],
                             "min_w": SIGN_MIN_W,
                             "scene": gate_stat["scene"],
                             "agree": auto_state.get("agree"),
                             "prob": auto_state.get("prob"),
                             "hard": hard_stat["saved"],
                             "lock": {"dots": lock_stat.get("dots", 0), "box": lock_stat.get("box")},
                             "temp": read_temp()})
        elif path == "/decide":
            # 调参用：看投票窗口里现在攒了什么
            json_resp(conn, {"hist": [[h[0], round(h[1], 2), h[2]] for h in DEC.hist],
                             "digit": DEC.digit, "pending": DEC.pending[0] if DEC.pending else None,
                             "rejected": DEC.rejected,
                             "vote_keep": decide.VOTE_KEEP, "min_prob": decide.DIGIT_MIN_PROB,
                             "reject_prob": decide.REJECT_PROB,
                             "min_agree": decide.MIN_VOTES_AGREE, "dwell": decide.DIGIT_MIN_DWELL})
        elif path == "/last.jpg":
            with img_lock:
                data = last_shot
            if data:
                http(conn, 200, "image/jpeg", data)
            else:
                http(conn, 404, "text/plain", "no capture")
        elif path == "/probe":
            try:
                x = int(q.get("x", ["0"])[0])
                y = int(q.get("y", ["0"])[0])
                with img_lock:
                    bgr = last_bgr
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

AUTO_DIGIT_EVERY = 4
AUTO_TARGET_DT = 0.20
AUTO_FAST_DT = 0.10
last_view = 0.0

def auto_loop():
    # 常驻：灯每圈看，数字隔几圈看一次，变了才发。没人看网页就不编码 JPEG。
    global last_bgr, last_jpg
    print("AUTO loop start", flush=True)
    n = 0
    while not auto_stop.is_set():
        # 相机同一时刻只能一个人读：网页 /capture 也走 run_lock，这里不拿锁就会
        # 两边同时 cam.read()，后到的那个报 "camera read failed"。
        if not run_lock.acquire(timeout=2.0):
            pytime.sleep(0.05)
            continue
        try:
            t0 = pytime.time()
            n += 1
            try:
                img = grab()
                try:
                    small = img.resize(320, 240)
                except Exception:
                    small = img
                watching = (t0 - last_view) < 2.0
                if watching:
                    with img_lock:
                        last_bgr = img
                        last_jpg = jpeg_bytes(small, 55)
                light, lights = lights_of(small, img.width(), img.height())
                apply_light(light, lights)
                auto_state["loops"] += 1
                if n % AUTO_DIGIT_EVERY == 0:
                    top, digit, prob, agree = digit_once(img)
                    ok, scene = scene_gate(img)
                    too_small, sign_w = size_gate()
                    if too_small:
                        ok = False
                    scene = dict(scene or {})
                    scene["w"] = sign_w
                    gate_stat["scene"] = scene
                    auto_state["scene"] = scene
                    if ok:
                        apply_digit(top, digit, agree)
                    else:
                        gate_stat["gated"] += 1
                    maybe_save_hard(img, digit, prob, agree and ok)
                    auto_state["digits"] = auto_state.get("digits", 0) + 1
                    auto_state["agree"] = agree
                    auto_state["prob"] = prob
            except Exception as exc:
                print("auto error:", exc, flush=True)
                pytime.sleep(0.5)
        finally:
            run_lock.release()
        target = AUTO_FAST_DT if (pytime.time() - last_view) < 2.0 else AUTO_TARGET_DT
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
