"""signlock.py - 自动锁定灯牌并等比放大（不改变形状）

思路：灯牌 = 一堆等距的亮点点阵。所以不用"找红色块"（会被场地红道具骗），
而是找亮点 -> 按点距做单链聚类 -> 取最大的一簇 -> 外接框扩 1.3 倍取正方形裁切。
正方形裁切 + 正方形输入（FIT_CONTAIN）= 不拉伸、不变形。
纯逻辑，不 import maix，方便在电脑上单测。
"""
import math

# LED 灯点：亮度高，芯偏黄绿（过曝），红面板 b 低 a 高
TH_DOT = [[62, 100, -25, 45, 8, 127], [45, 100, 40, 127, 25, 127]]
# 兜底：暗一点的灯点（远距离、曝光低时）
TH_DOT_LOW = [[40, 100, -30, 50, 5, 127]]
TH_RED = [[15, 100, 35, 127, 15, 127]]

MIN_DOTS = 10
MAX_DOTS = 120
PAD = 1.30


def _dots(img, th, area_min=2, max_side=48):
    """找候选灯点。注意必须设上限：area_threshold 太小的时候 640x480 上会返回
    几千个噪点，而 _cluster 是 O(n^2) 的纯 Python，会把整台机器拖死（实测 load 飙到 4.5、
    HTTP 全部超时）。所以这里既过滤尺寸，也硬性截断数量。"""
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
    for _a, cx, cy in cand:
        pts.append((cx, cy))
    return pts


def _cluster(pts):
    n = len(pts)
    if n == 0 or n > MAX_DOTS:
        return []
    nn = []
    for i in range(n):
        d = 1e9
        for j in range(n):
            if i == j:
                continue
            d = min(d, math.hypot(pts[i][0] - pts[j][0], pts[i][1] - pts[j][1]))
        nn.append(d)
    nn.sort()
    step = nn[len(nn) // 2] if nn else 8.0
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
    """兜底：远距离时灯点糊在一起、点不出簇，就先找"最亮的红色区域"当牌子。
    亮的是 LED 牌（meanL 60+），暗的是场地涂红道具（meanL 20 左右）。"""
    try:
        reds = img.find_blobs(TH_RED, area_threshold=200, merge=True)
    except Exception:
        return None, 0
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
        return None, 0
    side = max(best[2], best[3]) * 1.15
    cx, cy = best[0] + best[2] / 2.0, best[1] + best[3] / 2.0
    side = min(side, min(img.width(), img.height()))
    x = int(max(0, min(img.width() - side, cx - side / 2.0)))
    y = int(max(0, min(img.height() - side, cy - side / 2.0)))
    return (x, y, int(side)), int(best[2] * best[3])


def detect(img):
    """返回 (box, info)。box = (x, y, side) 正方形；info 里是点数和点距，方便调参与排查。
    先按点阵聚类（最可靠），失败了再用红色自发光区域兜底。"""
    for th, area_min in ((TH_DOT, 2), (TH_DOT_LOW, 1)):
        pts = _dots(img, th, area_min=area_min)
        grp = _cluster(pts)
        if len(grp) >= MIN_DOTS:
            xs = [p[0] for p in grp]
            ys = [p[1] for p in grp]
            bw, bh = max(xs) - min(xs), max(ys) - min(ys)
            if bw < 6 or bh < 6:
                continue
            side = max(bw, bh) * PAD
            side = min(side, min(img.width(), img.height()))
            cx, cy = (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0
            x = int(max(0, min(img.width() - side, cx - side / 2.0)))
            y = int(max(0, min(img.height() - side, cy - side / 2.0)))
            info = {"dots": len(grp), "all": len(pts), "w": int(bw), "h": int(bh), "how": "dots"}
            return (x, y, int(side)), info
    box, area = _red_box(img)
    if box is not None:
        return box, {"dots": 0, "all": 0, "w": 0, "h": 0, "area": area, "how": "red"}
    return None, {"dots": 0, "all": 0, "w": 0, "h": 0, "how": "none"}
