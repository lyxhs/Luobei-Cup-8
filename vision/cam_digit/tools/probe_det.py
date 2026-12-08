#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""在相机上体检检测模型：抽若干张实测帧，看框得准不准。

用法（相机上）：
    python3 /root/probe_det.py /root/models/335220/model_335220.mud /root/dataset/2_216.jpg ...
    python3 /root/probe_det.py MODEL.mud --dir /root/dataset --n 20

每张图打印：检出框（x,y,w,h）、置信度、是否与人工标注吻合（若同目录有同名 txt）。
"""
import os
import sys

import image as maix_image
import nn

CONF = float(os.environ.get("DET_CONF", "0.35"))


def load(path):
    for name in ("YOLO11", "YOLOv5"):
        cls = getattr(nn, name, None)
        if cls is None:
            continue
        try:
            det = cls(model=path)
            print("loaded %s: %s" % (name, path))
            return det
        except Exception as exc:
            print("  %s failed: %s" % (name, exc))
    raise SystemExit("模型加载失败")


def iou(a, b):
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    x0 = max(ax, bx)
    y0 = max(ay, by)
    x1 = min(ax + aw, bx + bw)
    y1 = min(ay + ah, by + bh)
    inter = max(0, x1 - x0) * max(0, y1 - y0)
    union = aw * ah + bw * bh - inter
    return inter / float(union) if union > 0 else 0.0


def truth(path):
    lab = path[:-4] + ".txt"
    if not os.path.exists(lab):
        return None
    line = open(lab).read().split()
    if len(line) < 5:
        return None
    _c, cx, cy, w, h = [float(v) for v in line[:5]]
    im = maix_image.load(path)
    W, H = im.width(), im.height()
    return (int((cx - w / 2) * W), int((cy - h / 2) * H), int(w * W), int(h * H))


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    det = load(sys.argv[1])
    args = sys.argv[2:]
    paths = []
    if args and args[0] == "--dir":
        d = args[1]
        n = 20
        if "--n" in args:
            n = int(args[args.index("--n") + 1])
        paths = [os.path.join(d, f) for f in sorted(os.listdir(d)) if f.endswith(".jpg")][:n]
    else:
        paths = args

    hit = 0
    for p in paths:
        img = maix_image.load(p)
        objs = det.detect(img, conf_th=CONF, iou_th=0.45)
        gt = truth(p)
        if not objs:
            print("%-18s 没检出" % os.path.basename(p))
            continue
        best = max(objs, key=lambda o: o.score)
        box = (best.x, best.y, best.w, best.h)
        if gt is None:
            print("%-18s 框=(%d,%d,%d,%d) 分=%.2f" % (os.path.basename(p), box[0], box[1], box[2], box[3], best.score))
            continue
        v = iou(box, gt)
        ok = v >= 0.5
        hit += ok
        print("%-18s 框=(%d,%d,%d,%d) 分=%.2f 真值=(%d,%d,%d,%d) IoU=%.2f %s"
              % (os.path.basename(p), box[0], box[1], box[2], box[3], best.score,
                 gt[0], gt[1], gt[2], gt[3], v, "OK" if ok else "偏差"))
    rated = sum(1 for p in paths if truth(p) is not None)
    if rated:
        print("IoU>=0.5 命中 %d/%d" % (hit, rated))


if __name__ == "__main__":
    main()
