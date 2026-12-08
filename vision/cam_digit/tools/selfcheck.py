# selfcheck.py - 现场自检，相机上跑，逐项打 OK/FAIL
#   python3 /root/selfcheck.py              普通检查（不碰串口、不抢相机）
#   python3 /root/selfcheck.py --serial     顺带发 6 帧测试帧给电控
#   python3 /root/selfcheck.py --camera     服务没跑时，自己开相机测一帧
import os
import sys
import time
import json
import urllib.request

MODEL = os.environ.get("MODEL", "/root/models/335236/model_335236.mud")
SERIAL_DEV = os.environ.get("UART_DEV", "/dev/serial0")
HTTP = "http://127.0.0.1:8080/serial"

ok_n = 0
bad_n = 0


def report(name, ok, info=""):
    global ok_n, bad_n
    if ok:
        ok_n += 1
    else:
        bad_n += 1
    print("%-4s %-22s %s" % ("OK" if ok else "FAIL", name, info), flush=True)


def http_get(url, timeout=3):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", "ignore"))


def check_system():
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            t = int(f.read().strip()) / 1000.0
        report("温度", True, "%.1f C" % t)
    except Exception as e:
        report("温度", False, str(e))
    try:
        mem = {}
        with open("/proc/meminfo") as f:
            for line in f:
                k, v = line.split(":")[0], line.split()[1]
                if k in ("MemTotal", "MemAvailable"):
                    mem[k] = int(v) // 1024
        report("内存", mem.get("MemAvailable", 0) > 8000,
               "总 %d MB / 可用 %d MB" % (mem.get("MemTotal", 0), mem.get("MemAvailable", 0)))
    except Exception as e:
        report("内存", False, str(e))


def check_model():
    report("模型文件", os.path.exists(MODEL), MODEL)
    try:
        import nn
        c = nn.Classifier(model=MODEL)
        report("模型加载", True, "标签 %s" % c.labels)
        return c
    except Exception as e:
        report("模型加载", False, str(e))
        return None


def check_service():
    try:
        s = http_get(HTTP)
        report("网页服务", True, "已发 %s 帧, 设备 %s" % (s.get("sent"), s.get("dev")))
        report("串口打开", bool(s.get("open")), "last=%s err=%s" % (s.get("last"), s.get("error")))
        return True, s
    except Exception as e:
        report("网页服务", False, "127.0.0.1:8080 无响应 (%s)" % e)
        return False, {}


def check_camera(clf):
    try:
        from maix import camera
        cam = camera.Camera(640, 480)
        cam.skip_frames(10)
        img = cam.read()
        report("相机出图", img is not None, "%dx%d" % (img.width(), img.height()))
        if clf is not None and img is not None:
            clf.classify(img.copy(), fit=0)
            res = clf.classify(img.copy(), fit=0)
            best = max(res, key=lambda t: t[1]) if res else None
            report("推理一次", best is not None,
                   "标签 %s 分数 %.3f" % (clf.labels[best[0]] if best else "?", best[1] if best else 0))
        return True
    except Exception as e:
        report("相机出图", False, str(e))
        return False


def serial_frames():
    try:
        import serial6
    except Exception as e:
        report("串口帧模块", False, str(e))
        return
    try:
        fd = os.open(SERIAL_DEV, os.O_RDWR | os.O_NONBLOCK)
        report("串口设备", True, SERIAL_DEV)
    except Exception as e:
        report("串口设备", False, "%s (%s)" % (SERIAL_DEV, e))
        return
    plan = [(serial6.CMD_LIGHT, 0x01, "红"), (serial6.CMD_LIGHT, 0x02, "绿"),
            (serial6.CMD_LIGHT, 0x03, "黄"), (serial6.CMD_LIGHT, 0x00, "无灯"),
            (serial6.CMD_ROUTE, 0x01, "路线1"), (serial6.CMD_ROUTE, 0x02, "路线2"),
            (serial6.CMD_ROUTE, 0x03, "路线3"), (serial6.CMD_ROUTE, 0x00, "路线空")]
    for cmd, data, name in plan:
        frame = serial6.build_frame(cmd, data)
        try:
            os.write(fd, frame)
            print("     %-8s %s" % (name, frame.hex().upper()), flush=True)
        except Exception as e:
            print("     %-8s 写失败 %s" % (name, e), flush=True)
        time.sleep(0.4)
    os.close(fd)
    report("串口发送", True, "上面 8 帧，每 0.4s 一帧，看电控那边收没收到")


def main():
    print("==== MaixCAM 自检 ====", flush=True)
    check_system()
    clf = check_model()
    up, st = check_service()
    if not up:
        report("串口打开", False, "服务没跑，串口状态未知")
        if "--camera" in sys.argv:
            check_camera(clf)
        else:
            print("     (加 --camera 可单独测相机出图)")
    if "--serial" in sys.argv:
        if up:
            print("     提示：服务同时在发心跳，下面的帧会混在一起，让电控看 0.4s 间隔的那组")
        serial_frames()
    print("==== 结果：%d 项 OK，%d 项 FAIL ====" % (ok_n, bad_n), flush=True)
    return 0 if bad_n == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

