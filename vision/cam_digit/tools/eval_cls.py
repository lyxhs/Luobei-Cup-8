# tools/eval_cls.py —— 在相机上测分类模型：按类别子目录逐张判，打印混淆矩阵和准确率
#
# 用法（相机上跑，先停掉 web_test 服务，同一时间只能有一个程序用 NPU）：
#   python3 eval_cls.py /root/cls_355 /root/models/335236/model_335236.mud
#
# 目录结构：/root/cls_355/1/*.jpg、2/*.jpg、3/*.jpg
# 注意：MaixPy 的 classify() 返回的是上一次推理结果（滞后一帧），所以每张图连调两次取第二次。
import os
import sys

from maix import camera, image, nn

SUB = ("1", "2", "3")


def load(mud):
    clf = nn.Classifier(model=mud)
    return clf


def classify(clf, img):
    clf.classify(img)
    res = clf.classify(img)
    best_i, best_p = 0, 0.0
    for idx, p in res:
        if p > best_p:
            best_i, best_p = idx, p
    label = str(clf.labels[best_i])
    return label, best_p


def main():
    root = sys.argv[1]
    mud = sys.argv[2]
    clf = load(mud)
    print("模型 labels =", clf.labels, flush=True)

    total = ok = 0
    conf = {}
    for truth in SUB:
        d = os.path.join(root, truth)
        if not os.path.isdir(d):
            print("跳过（没有目录）", d)
            continue
        n = right = 0
        for f in sorted(os.listdir(d)):
            if not f.lower().endswith((".jpg", ".jpeg", ".png")):
                continue
            img = image.load(os.path.join(d, f))
            if img is None:
                continue
            pred, p = classify(clf, img)
            n += 1
            conf[(truth, pred)] = conf.get((truth, pred), 0) + 1
            if pred == truth:
                right += 1
        total += n
        ok += right
        rate = (100.0 * right / n) if n else 0.0
        print("真实 %s: %d/%d = %.1f%%" % (truth, right, n, rate), flush=True)

    print("总计 %d/%d = %.1f%%" % (ok, total, (100.0 * ok / total) if total else 0.0), flush=True)
    print("混淆（真实->预测: 次数）:")
    for k in sorted(conf):
        print("  %s -> %s : %d" % (k[0], k[1], conf[k]))


if __name__ == "__main__":
    main()
