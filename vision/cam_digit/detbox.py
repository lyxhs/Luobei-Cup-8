# detbox.py —— 找牌的统一入口
# 有检测模型（YOLO）就用模型；没配 DET 或者模型没检出，退回 signlock 的点阵规则。
#
# 用法：DET=/root/models/335220 python3 web_test.py
#       DET_CONF 默认 0.35，调高更保守（宁可漏检也别乱框）
#
# 返回值和 signlock.detect 保持一致，这样上层代码不用管用的是哪种方式：
#   box  = (x, y, side)  正方形框（下游按 box[2] 取边长）
#   info = {"dots", "w", "h", "how", "score"}
import os

import signlock

DET = os.environ.get("DET", "")
DET_CONF = float(os.environ.get("DET_CONF", "0.35"))

_det = None
_tried = False


def _load():
    global _det, _tried
    if not DET or _tried:
        return _det
    _tried = True
    try:
        import nn
    except Exception as exc:
        print("detbox: 没有 nn 模块，只能在相机上跑检测（%s）" % exc)
        return None
    # MaixPy 里 YOLO11 和 YOLOv5 是两个类，两种模型板子上都有，挨个试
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
    det = _load() if DET else None
    if det is not None:
        try:
            objs = det.detect(img, conf_th=DET_CONF, iou_th=0.45)
        except Exception as exc:
            print("detbox: detect 异常 %s" % exc)
            objs = []

        # 只要分数最高的那个：场上理论上只有一块牌，多个框反而容易选错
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
