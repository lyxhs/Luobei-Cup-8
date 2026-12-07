# make_yolo_set.py - 在 MaixCAM 上跑：把 /root/dataset 的原始帧做成 YOLO 检测集
#
#   setsid python3 /root/make_yolo_set.py > /tmp/yolo.log 2>&1 &
#
# 输出 /root/yolo/：
#   images/*.jpg      原图（640x480，不裁剪）
#   labels/*.txt      YOLO 格式：0 cx cy w h（全归一化到 0~1，单个类别"牌"）
#   preview/*.jpg     把框画回去的缩略图，人工抽查用
#   failed.txt        锁不到牌、没进训练集的帧
#
# 框来自 signlock.detect()，也就是现在线上真正用的那把尺子——
# 标注和推理用同一套定位，训出来的检测器至少不会比现在的规则差。
import os
import sys

sys.path.insert(0, "/root")

import image
import signlock

SRC = "/root/dataset"
OUT = "/root/yolo"
CLS = 0            # 只有一个类别：数字牌


def main():
    for sub in ("images", "labels", "preview"):
        d = os.path.join(OUT, sub)
        if not os.path.exists(d):
            os.makedirs(d)

    names = sorted([n for n in os.listdir(SRC) if n.endswith(".jpg")])
    failed = []
    ok = 0
    too_small = 0

    for i, name in enumerate(names):
        img = image.load(os.path.join(SRC, name))
        W, H = img.width(), img.height()
        box, _info = signlock.detect(img)
        if box is None:
            failed.append(name)
            continue

        # signlock 给的是正方形 (x, y, side)，YOLO 要 x/y/w/h —— 方框直接当 w=h=side
        x, y, w = int(box[0]), int(box[1]), int(box[2])
        h = w
        # 框太小（远处糊成一小团）对检测器没意义，也不许进训练集
        if w < 24 or h < 24:
            too_small += 1
            failed.append(name)
            continue

        cx = (x + w / 2.0) / W
        cy = (y + h / 2.0) / H
        nw = w / float(W)
        nh = h / float(H)
        with open(os.path.join(OUT, "labels", name[:-4] + ".txt"), "w") as f:
            f.write("%d %.6f %.6f %.6f %.6f\n" % (CLS, cx, cy, nw, nh))

        img.save(os.path.join(OUT, "images", name))
        img.draw_rect(int(x), int(y), int(w), int(h), color=(0, 255, 0), thickness=2)
        img.save(os.path.join(OUT, "preview", name))
        ok += 1

        if (i + 1) % 50 == 0:
            print("... %d/%d  已标 %d  失败 %d" % (i + 1, len(names), ok, len(failed)), flush=True)

    with open(os.path.join(OUT, "failed.txt"), "w") as f:
        for n in failed:
            f.write(n + "\n")

    print("DONE 总 %d  标上 %d  失败 %d（其中太小 %d）" % (len(names), ok, len(failed), too_small))
    print("输出:", OUT)


if __name__ == "__main__":
    main()
