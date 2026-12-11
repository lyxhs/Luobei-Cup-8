# annotate_local.py - 在电脑上给原始帧预标 YOLO 框（不需要相机）
#
#   python annotate_local.py <原始帧目录> <输出目录>
#
# 思路和 signlock 一样：找亮点 -> 按密度聚类 -> 取外接方框。
# 只是这里用 numpy 复刻，不依赖 maix 的 image 模块，所以电脑上就能跑。
#
# 输出 <输出目录>/images、labels、preview，以及 misses.txt（没找到牌的帧）
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

CELL = 8          # 聚类网格边长（像素）
MIN_HOT = 2       # 一个格子至少几个亮点像素才算"有东西"
MIN_SIDE = 24     # 框太小不要（远处糊成一小团）
MAX_SIDE = 620    # 特写帧里点阵能占满画面，别把大簇当噪声扔了
PAD = 1.15        # 外扩一点，给分类器留边
REL = 0.35        # 只保留密度不低于最大簇 35% 的簇，把零散灯点排除
SIDE_CAP = 0.62   # 最终框边长不超过画面短边的 62%，避免一扩就吞掉整个场景
RED_FRAC = 0.35   # 红色占比超过这个就当"整幅都是牌"的特写帧


def bright_mask(arr):
    # 必须用 int32：587*255 早就超过 int16 了，用 int16 会溢出成负数，整张图判成黑
    r = arr[:, :, 0].astype(np.int32)
    g = arr[:, :, 1].astype(np.int32)
    b = arr[:, :, 2].astype(np.int32)
    lum = (299 * r + 587 * g + 114 * b) // 1000
    return (lum > 165) & (r > 150) & (g > 110)


def clusters(hot):
    gh, gw = hot.shape
    seen = np.zeros_like(hot, dtype=bool)
    out = []
    for y in range(gh):
        for x in range(gw):
            if not hot[y, x] or seen[y, x]:
                continue
            stack = [(y, x)]
            seen[y, x] = True
            cells = []
            while stack:
                cy, cx = stack.pop()
                cells.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < gh and 0 <= nx < gw and hot[ny, nx] and not seen[ny, nx]:
                            seen[ny, nx] = True
                            stack.append((ny, nx))
            out.append(cells)
    return out


def red_fallback(arr):
    # 特写帧：整幅几乎都是红色灯板，点阵铺满画面，直接给画面中央一个大方框
    r = arr[:, :, 0].astype(np.int32)
    g = arr[:, :, 1].astype(np.int32)
    b = arr[:, :, 2].astype(np.int32)
    red = (r >= 60) & ((r - np.maximum(g, b)) >= 25)
    if red.mean() < RED_FRAC:
        return None
    H, W = arr.shape[:2]
    side = int(min(W, H) * 0.8)
    return ((W - side) // 2, (H - side) // 2, side, W, H)


def box_of(cells):
    ys = [c[0] for c in cells]
    xs = [c[1] for c in cells]
    y0, y1 = min(ys) * CELL, (max(ys) + 1) * CELL
    x0, x1 = min(xs) * CELL, (max(xs) + 1) * CELL
    return x0, y0, x1 - x0, y1 - y0


def annotate(path):
    img = Image.open(path).convert("RGB")
    arr = np.asarray(img)
    H, W = arr.shape[:2]
    # 先看是不是"整幅红板"的特写：这种帧点阵铺满画面，聚类会被切碎，直接给大方框
    rb = red_fallback(arr)
    if rb is not None:
        return rb, 0, True
    mask = bright_mask(arr)
    gh, gw = H // CELL, W // CELL
    m = mask[:gh * CELL, :gw * CELL].reshape(gh, CELL, gw, CELL)
    hot = m.sum(axis=(1, 3)) >= MIN_HOT

    groups = clusters(hot)
    if not groups:
        return red_fallback(arr), 0, True

    # 先各自算框，按"合理大小 + 接近正方形"筛一遍，避免把天花板灯/窗光算成一簇
    cand = []
    for g in groups:
        x, y, w, h = box_of(g)
        side = max(w, h)
        if side < MIN_SIDE or side > MAX_SIDE:
            continue
        if w and h and not (0.55 <= float(w) / float(h) <= 1.8):
            continue
        cand.append((len(g), x, y, w, h))
    if not cand:
        return red_fallback(arr), 0, True

    # 以点最多的那簇为锚，逐步把"贴得够近"的簇并进来：
    # 牌的点阵常被分成几段，但远处的灯/窗不该被并进来，所以按当前框的边长的 60% 逐步扩张。
    cand.sort(reverse=True)
    n0, ax, ay, aw, ah = cand[0]
    xs0, ys0, xs1, ys1 = ax, ay, ax + aw, ay + ah
    cells_total = n0
    rest = cand[1:]
    changed = True
    grow_cap = 2.2 * max(aw, ah, 40)   # 并进来的点最多让框长到锚框的 2.2 倍，防止把整扇窗并进来
    while changed and rest:
        changed = False
        w, h = xs1 - xs0, ys1 - ys0
        reach = 0.6 * max(w, h, 40)
        keep = []
        for item in rest:
            n, x, y, cw, ch = item
            cx, cy = x + cw / 2.0, y + ch / 2.0
            if (xs0 - reach) <= cx <= (xs1 + reach) and (ys0 - reach) <= cy <= (ys1 + reach):
                nx0, ny0 = min(xs0, x), min(ys0, y)
                nx1, ny1 = max(xs1, x + cw), max(ys1, y + ch)
                if max(nx1 - nx0, ny1 - ny0) <= grow_cap:
                    xs0, ys0, xs1, ys1 = nx0, ny0, nx1, ny1
                    cells_total += n
                    changed = True
                    continue
            keep.append(item)
        rest = keep

    w, h = xs1 - xs0, ys1 - ys0
    side = int(max(w, h) * PAD)
    side = max(MIN_SIDE, min(side, MAX_SIDE, min(W, H)))
    cx, cy = xs0 + w / 2.0, ys0 + h / 2.0
    bx = int(max(0, min(W - side, cx - side / 2.0)))
    by = int(max(0, min(H - side, cy - side / 2.0)))
    return (bx, by, side, W, H), cells_total, False


def main():
    src, out = sys.argv[1], sys.argv[2]
    for sub in ("images", "labels", "preview"):
        os.makedirs(os.path.join(out, sub), exist_ok=True)

    names = []
    for root, _dirs, files in os.walk(src):
        for n in sorted(files):
            if n.lower().endswith(".jpg"):
                names.append(os.path.join(root, n))
    ok = 0
    miss = []
    fb = []
    for path in names:
        name = os.path.basename(path)
        box, cells, is_fb = annotate(path)
        if box is None:
            miss.append(name)
            continue
        bx, by, side, W, H = box
        if is_fb:
            fb.append(name)
        cx, cy = (bx + side / 2.0) / W, (by + side / 2.0) / H
        nw = side / float(W)
        nh = side / float(H)
        with open(os.path.join(out, "labels", name[:-4] + ".txt"), "w") as f:
            f.write("0 %.6f %.6f %.6f %.6f\n" % (cx, cy, nw, nh))
        img = Image.open(path).convert("RGB")
        img.save(os.path.join(out, "images", name), quality=90)
        draw = ImageDraw.Draw(img)
        draw.rectangle([bx, by, bx + side, by + side], outline=(0, 255, 0), width=2)
        img.save(os.path.join(out, "preview", name), quality=85)
        ok += 1

    with open(os.path.join(out, "misses.txt"), "w") as f:
        for n in miss:
            f.write(n + "\n")
    with open(os.path.join(out, "fallback.txt"), "w") as f:
        for n in fb:
            f.write(n + "\n")
    print("总 %d  标上 %d  没找到 %d  特写兜底 %d" % (len(names), ok, len(miss), len(fb)))


if __name__ == "__main__":
    main()
