# signlock.py —— 在画面里把灯牌框出来，再按正方形裁好交给分类
import math

# LAB 阈值。第一组是正常点，第二组是过曝、芯偏黄绿的（近距离常见）
TH_DOT = [[62, 100, -25, 45, 8, 127], [45, 100, 40, 127, 25, 127]]
TH_DOT_LOW = [[40, 100, -30, 50, 5, 127]]
TH_RED = [[15, 100, 35, 127, 15, 127]]

MIN_DOTS = 10      # 少于这个数算没找到牌
MAX_DOTS = 120     
PAD = 1.30         # 外接框放大系数


def _dots(img, th, area_min=2, max_side=48):
    """在一帧里找亮点，返回中心点列表。"""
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
    for _, cx, cy in cand:
        pts.append((cx, cy))
    return pts


def _cluster(pts):
    """按最近邻间距把点分团，返回点数最多的那一团。"""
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
    """兜底：牌子太远、点糊成一片时找不到点，就找最亮的红色区域。"""
    try:
        reds = img.find_blobs(TH_RED, area_threshold=200, merge=True)
    except Exception:
        return None, 0
    best, best_l = None, -1.0
    for b in reds:
        x, y, w, h = b.rect()
        if w < 14 or h < 14:
            continue
        # 太大的一般是墙面/背景，不是牌子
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
    """返回 (box, info)。box=(x,y,side) 给下游裁图；info 是调试用的中间量。"""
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
