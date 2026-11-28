
# maix_digit.py - MaixCAM 数字识别（1/2/3，自动转正网格）
# 用法: python3 maix_digit.py          单次识别
#       python3 maix_digit.py --live   连续识别
import sys
from maix import camera, image
import cv2
import numpy as np

TEMPLATES = {
    "1": ["00110000","01110000","00110000","00110000","00110000","00110000","11111100","00000000"],
    "2": ["01111000","11001100","00001100","00011110","00111000","01100000","11111100","00000000"],
    "3": ["01111000","11001100","00001100","00111000","11001100","01111000","00000000","00000000"],
}

def cluster(vals, gap=30):
    vals = sorted(vals)
    gs = []
    for v in vals:
        if not gs or v - gs[-1][-1] > gap:
            gs.append([v])
        else:
            gs[-1].append(v)
    return [sum(g) / len(g) for g in gs]

def find_dots(bgr, use_sat):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    if use_sat:
        mask = ((s < 180) & (v > 150)).astype(np.uint8) * 255
    else:
        mask = (v > 230).astype(np.uint8) * 255
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    dots = []
    for c in cnts:
        a = cv2.contourArea(c)
        if a < 100 or a > 3000:
            continue
        M = cv2.moments(c)
        if M["m00"] == 0:
            continue
        dots.append((M["m10"] / M["m00"], M["m01"] / M["m00"]))
    return dots

def best_rotation(dots):
    pts = np.array(dots, dtype=np.float32)
    c = pts - pts.mean(axis=0)
    best = None
    for ang in range(-20, 21, 2):
        th = np.radians(ang)
        R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
        rot = c @ R.T
        nc = len(cluster(list(rot[:, 0])))
        nr = len(cluster(list(rot[:, 1])))
        score = abs(nc - 6) + abs(nr - 7)
        if best is None or score < best[0]:
            best = (score, ang, rot)
    return best

def recognize(bgr):
    dots = find_dots(bgr, True)
    if len(dots) < 5 or len(dots) > 45:
        dots = find_dots(bgr, False)
    if len(dots) < 5:
        return None, len(dots), 999
    score, ang, rot = best_rotation(dots)
    cols = cluster(list(rot[:, 0]))
    rows = cluster(list(rot[:, 1]))
    grid = [["0"] * len(cols) for _ in rows]
    for (x, y) in rot:
        ci = min(range(len(cols)), key=lambda i: abs(cols[i] - x))
        ri = min(range(len(rows)), key=lambda i: abs(rows[i] - y))
        if abs(cols[ci] - x) < 35 and abs(rows[ri] - y) < 35:
            grid[ri][ci] = "1"
    pat = ["".join(r) + "0" * (8 - len(cols)) for r in grid]
    while len(pat) < 8:
        pat.append("00000000")
    pat = pat[:8]
    best, bd = None, 999
    for name, tpl in TEMPLATES.items():
        d = sum(1 for r in range(8) for c in range(8) if pat[r][c] != tpl[r][c])
        if d < bd:
            bd, best = d, name
    return (best if bd <= 30 else None), len(dots), bd

def main():
    cam = camera.Camera(640, 480)
    live = "--live" in sys.argv
    last = None
    while True:
        img = cam.read()
        bgr = image.image2cv(img)
        result, nd, bd = recognize(bgr)
        txt = "digit=%s dots=%d diff=%d" % (result, nd, bd)
        if not live:
            print("RESULT", txt)
            img.save("/tmp/maix_digit_snap.jpg")
            break
        if txt != last:
            print(txt)
            last = txt

main()
