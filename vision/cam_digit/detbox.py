# yolo找号码牌
# 用法：DET=/root/models/335220 python3 web_test.py
#       DET_CONF 默认 0.35
#   box  = (x, y, side)  正方形框（下游按 box[2] 取边长）
#   info = {"dots", "w", "h", "how", "score"}
import os

import signlock

DET = os.environ.get("DET", "")
DET_CONF = float(os.environ.get("DET_CONF", "0.35"))

_det = None
_tried = False
_miss = 0


def _load():
    global _det, _tried
    if not DET or _tried:
        return _det
    _tried = True
    try:
        try:
            from maix import nn          # MaixPy 4.x 的正确写法
        except Exception:
            import nn                    # 老版本 MaixPy 才有顶层 nn
    except Exception as exc:
        print("detbox: 没有 nn 模块，只能在相机上跑检测（%s）" % exc)
        return None
    for name in ("YOLO11", "YOLOv5"):
        cls = getattr(nn, name, None)
        if cls is None:
            continue
        try:
            _det = cls(model=DET)
            print("detbox: 用 %s 找牌，conf=%.2f" % (name, DET_CONF))
            return _det
        except Exception as exc:
            print("detbox: %s 加载失败 %s" % (name, exc))
    return None


def detect(img):
    global _miss
    det = _load() if DET else None
    if det is not None:
        try:
            objs = det.detect(img, conf_th=DET_CONF, iou_th=0.45)
        except Exception as exc:
            print("detbox: detect 异常 %s" % exc)
            objs = []

        if not objs:
            # 别刷屏：每 40 次空检打一行，方便判断是"模型没认出来"还是"没跑"
            _miss += 1
            if _miss % 40 == 1:
                print("detbox: 本轮 0 框（conf=%.2f，累计空检 %d）" % (DET_CONF, _miss), flush=True)
        else:
            _miss = 0

        # 取分数最高
        best = None
        for o in objs:
            try:
                if best is None or o.score > best.score:
                    best = o
            except Exception:
                continue

        if best is not None:
            bw, bh = int(best.w), int(best.h)
            side = int(max(bw, bh) * 1.15)   # 和点阵框一样留 15% 余量
            side = max(8, min(side, min(img.width(), img.height())))
            x = int(best.x + bw / 2.0 - side / 2.0)
            y = int(best.y + bh / 2.0 - side / 2.0)
            x = max(0, min(img.width() - side, x))
            y = max(0, min(img.height() - side, y))
            info = {"dots": 0, "all": 0, "w": bw, "h": bh, "how": "yolo",
                    "score": float(best.score)}
            return (x, y, side), info

    return signlock.detect(img)
