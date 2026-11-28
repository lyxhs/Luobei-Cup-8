
# web_cam.py - MaixCAM 网页：实时画面 + 标定 + 拍照识别
import socket, threading
from maix import camera, image
import cv2
import numpy as np

TEMPLATES = {
    "1": ["00110000","01110000","00110000","00110000","00110000","00110000","11111100","00000000"],
    "2": ["01111000","11001100","00001100","00011110","00111000","01100000","11111100","00000000"],
    "3": ["01111000","11001100","00001100","00111000","11001100","01111000","00000000","00000000"],
}

from maix import nn
classifier = nn.Classifier(model="/root/models/332658/model_332658.mud")
TH_LIGHT = {
    "RED":    [[15, 100, 35, 127, 15, 127]],
    "YELLOW": [[45, 100, -30, 35, 40, 127]],
    "GREEN":  [[15, 100, -128, -25, -25, 90]],
}

cam = camera.Camera(640, 480)
cam_lock = threading.Lock()
last_jpg = [None]
corners = []   # [x1,y1,x2,y2,x3,y3,x4,y4] 标定角点

def read_bgr():
    with cam_lock:
        img = cam.read()
    return image.image2cv(img)

def warp_board(bgr, pts):
    S = 400
    src = np.array(pts, dtype=np.float32)
    dst = np.array([[0,0],[S,0],[S,S],[0,S]], dtype=np.float32)
    M = cv2.getPerspectiveTransform(src, dst)
    return cv2.warpPerspective(bgr, M, (S, S)), S

def recognize_warp(warp, S):
    if S is None:
        return None
    pat = []
    for r in range(8):
        line = ""
        for c in range(8):
            x = int((c + 0.5) * S / 8)
            y = int((r + 0.5) * S / 8)
            reg = warp[max(y-12,0):y+12, max(x-12,0):x+12]
            if reg.size == 0:
                line += "0"
                continue
            mean = reg.reshape(-1, 3).mean(axis=0)
            b, g, rr = mean
            line += "1" if (rr > 170 and rr > g + 40) else "0"
        pat.append(line)
    best, bd = None, 999
    for name, tpl in TEMPLATES.items():
        d = sum(1 for r in range(8) for c in range(8) if pat[r][c] != tpl[r][c])
        if d < bd:
            bd, best = d, name
    return (best if bd <= 30 else None), bd, pat

def handle(conn):
    try:
        req = conn.recv(4096).decode(errors="ignore")
        path = req.split(" ")[1] if len(req.split(" ")) > 1 else "/"
        if path.startswith("/snap"):
            bgr = read_bgr()
            ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 85])
            data = jpg.tobytes()
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(data)).encode() + b"\r\n\r\n" + data)
        elif path.startswith("/set_corners"):
            from urllib.parse import parse_qs, urlparse
            q = parse_qs(urlparse(path).query)
            if "p" in q:
                corners.clear()
                for item in q["p"][0].split(";"):
                    x, y = item.split(",")
                    corners.extend([float(x), float(y)])
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/plain\r\n\r\nOK")

        elif path.startswith("/collect"):
            import os
            counts = {}
            for d in ["1", "2", "3"]:
                counts[d] = len([x for x in os.listdir("/root/dataset") if x.startswith(d + "_")]) if os.path.isdir("/root/dataset") else 0
            html = ("<html><head><meta charset='utf-8'><title>采数据</title></head>"
                    "<body style='background:#111;color:#fff;font-family:sans-serif;text-align:center'>"
                    "<h2>采集训练照片</h2>"
                    "<img src='/stream' style='max-width:95%%;border:2px solid #333'>"
                    "<br><br>"
                    "<a href='/save?label=1' style='display:inline-block;padding:14px 28px;background:#2a9d8f;color:#fff;font-size:22px;text-decoration:none;border-radius:8px;margin:6px'>存为 1 (已有 %d)</a>"
                    "<a href='/save?label=2' style='display:inline-block;padding:14px 28px;background:#e76f51;color:#fff;font-size:22px;text-decoration:none;border-radius:8px;margin:6px'>存为 2 (已有 %d)</a>"
                    "<a href='/save?label=3' style='display:inline-block;padding:14px 28px;background:#e9c46a;color:#111;font-size:22px;text-decoration:none;border-radius:8px;margin:6px'>存为 3 (已有 %d)</a>"
                    "<br><br><a href='/' style='color:#4ade80'>返回首页</a>"
                    "</body></html>") % (counts["1"], counts["2"], counts["3"])
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n" + html.encode())
        elif path.startswith("/save"):
            import os
            from urllib.parse import parse_qs, urlparse
            label = parse_qs(urlparse(path).query).get("label", ["1"])[0]
            if not os.path.isdir("/root/dataset"):
                os.makedirs("/root/dataset")
            n = len([x for x in os.listdir("/root/dataset") if x.startswith(label + "_")])
            bgr = read_bgr()
            cv2.imwrite("/root/dataset/%s_%d.jpg" % (label, n), bgr)
            conn.sendall(b"HTTP/1.1 302 Found\r\nLocation: /collect\r\n\r\n")
        elif path.startswith("/calib"):
            html = ("<html><head><meta charset='utf-8'><title>标定</title></head>"
                    "<body style='background:#111;color:#fff;font-family:sans-serif;text-align:center'>"
                    "<h2>点灯牌 4 个角（顺序：左上 → 右上 → 右下 → 左下）</h2>"
                    "<canvas id='c' width='640' height='480' onclick='clicked(event)' style='border:2px solid #333;cursor:crosshair;max-width:95%'></canvas>"
                    "<p id='hint'>已点 0 / 4</p>"
                    "<script>"
                    "const cv=document.getElementById('c'); const ctx=cv.getContext('2d');"
                    "const im=new Image(); im.onload=()=>ctx.drawImage(im,0,0); im.src='/snap?t='+Date.now();"
                    "let pts=[];"
                    "function clicked(e){"
                    " const r=cv.getBoundingClientRect();"
                    " const x=Math.round((e.clientX-r.left)*640/r.width);"
                    " const y=Math.round((e.clientY-r.top)*480/r.height);"
                    " pts.push([x,y]);"
                    " ctx.drawImage(im,0,0);"
                    " ctx.fillStyle='yellow'; ctx.strokeStyle='yellow';"
                    " for(const p of pts){ctx.beginPath();ctx.arc(p[0],p[1],7,0,7);ctx.fill();}"
                    " document.getElementById('hint').innerText='已点 '+pts.length+' / 4';"
                    " if(pts.length===4){"
                    "  const s=pts.map(p=>p[0]+','+p[1]).join(';');"
                    "  fetch('/set_corners?p='+encodeURIComponent(s)).then(()=>{alert('标定已保存！');location.href='/';});"
                    " }"
                    "}"
                    "</script></body></html>")
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n" + html.encode())
        elif path.startswith("/capture"):
            bgr = read_bgr()
            ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            last_jpg[0] = jpg.tobytes()
            # 用 NPU 模型分类
            try:
                with cam_lock:
                    img_raw = cam.read()
                res = classifier.classify(img_raw, fit=image.Fit.FIT_FILL)
                # 红绿灯
                light = None
                best_area = 0
                for ln, th in TH_LIGHT.items():
                    for bb in img_raw.find_blobs(th, area_threshold=800, merge=True):
                        if bb.area() > best_area:
                            best_area = bb.area()
                            light = ln
                if res:
                    idx, prob = res[0]
                    label = classifier.labels[idx]
                    body = ("<html><head><meta charset='utf-8'></head>"
                            "<body style='background:#111;color:#fff;font-family:sans-serif;text-align:center'>"
                            "<h2>识别结果（NPU 模型）</h2>"
                            "<p style='font-size:48px;color:#4ade80'>数字: %s</p>"
                            "<p>置信度 %.2f</p><p style='font-size:32px;color:#f4a261'>红绿灯: %s</p>"
                            "<img src='/last' style='max-width:95%%'>"
                            "<br><br><a href='/' style='color:#4ade80;font-size:20px'>返回</a>"
                            "</body></html>") % (label, prob, light if light else "无")
                else:
                    body = "<html><body>没有结果</body></html>"
            except Exception as ex:
                body = "<html><body>分类出错: %s</body></html>" % ex
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n" + body.encode())
            return
            if len(corners) == 8:
                warp, S = warp_board(bgr, np.array(corners).reshape(4, 2))
                cv2.imwrite("/tmp/board_warp.jpg", warp)
                res = recognize_warp(warp, S)
                if res:
                    digit, bd, pat = res
                    body = ("<html><head><meta charset='utf-8'></head>"
                            "<body style='background:#111;color:#fff;font-family:sans-serif;text-align:center'>"
                            "<h2>识别结果（标定模式）</h2>"
                            "<p style='font-size:48px;color:#4ade80'>数字: %s</p>"
                            "<p>差异 %d</p><img src='/warp' style='max-width:95%%'>"
                            "<br><br><a href='/' style='color:#4ade80;font-size:20px'>返回</a>"
                            "</body></html>") % (digit if digit else "?", bd)
                else:
                    body = "<html><body>识别失败</body></html>"
            else:
                body = ("<html><body style='background:#111;color:#fff;text-align:center'>"
                        "<h2>还没标定</h2><p>请先点「开始标定」，点灯牌 4 个角</p>"
                        "<a href='/calib' style='color:#4ade80'>去标定</a></body></html>")
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n" + body.encode())
        elif path.startswith("/warp"):
            data = open("/tmp/board_warp.jpg", "rb").read() if __import__("os").path.exists("/tmp/board_warp.jpg") else b""
            if data:
                conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(data)).encode() + b"\r\n\r\n" + data)
            else:
                conn.sendall(b"HTTP/1.1 404 Not Found\r\n\r\n")
        elif path.startswith("/stream"):
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n")
            while True:
                bgr = read_bgr()
                ok, jpg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
                if not ok:
                    continue
                data = jpg.tobytes()
                conn.sendall(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(data)).encode() + b"\r\n\r\n" + data + b"\r\n")
        else:
            html = ("<html><head><meta charset='utf-8'><title>MaixCAM</title></head>"
                    "<body style='margin:0;background:#111;color:#fff;font-family:sans-serif;text-align:center'>"
                    "<h2>MaixCAM</h2>"
                    "<img src='/stream' style='max-width:95%%;border:2px solid #333'>"
                    "<br><br>"
                    "<a href='/calib' style='display:inline-block;padding:12px 26px;background:#e76f51;color:#fff;font-size:20px;text-decoration:none;border-radius:8px'>🎯 开始标定</a>"
                    "&nbsp;&nbsp;"
                    "<a href='/capture' style='display:inline-block;padding:12px 26px;background:#2a9d8f;color:#fff;font-size:20px;text-decoration:none;border-radius:8px'>📷 拍照识别</a>"
                    "</body></html>")
            conn.sendall(b"HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n\r\n" + html.encode())
    except Exception:
        pass
    finally:
        try:
            conn.close()
        except Exception:
            pass

srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", 8080))
srv.listen(10)
print("WEB ready", flush=True)
while True:
    conn, addr = srv.accept()
    threading.Thread(target=handle, args=(conn,), daemon=True).start()
