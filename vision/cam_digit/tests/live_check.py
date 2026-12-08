#!/usr/bin/env python3
# coding: utf-8
"""
在电脑上跑，直接看相机识别结果 + 抓当前画面。

  python3 live_check.py                 # 抓 5 次，存 5 张图
  python3 live_check.py -n 20           # 抓 20 次
  python3 live_check.py -w 30           # 连续看 30 秒
  python3 live_check.py -h 10.182.89.1  # 换 IP

只用标准库，不用装任何东西。图存在 ./out/ 下。
"""
import sys
import time
import json
import os
import argparse
import urllib.request
import urllib.error

OUT_DIR = "out"


def get(ip, path, timeout=5.0, binary=False):
    url = "http://%s:8080%s" % (ip, path)
    with urllib.request.urlopen(url, timeout=timeout) as r:
        data = r.read()
    return data if binary else json.loads(data.decode("utf-8", "replace"))


def save_shot(ip, tag):
    os.makedirs(OUT_DIR, exist_ok=True)
    name = os.path.join(OUT_DIR, "shot_%s.jpg" % tag)
    data = get(ip, "/last.jpg", binary=True)
    with open(name, "wb") as f:
        f.write(data)
    return name


def line_of(serial, cap=None):
    parts = []
    parts.append("digit=%s" % (serial.get("digit") or "-"))
    prob = serial.get("prob")
    parts.append("prob=%.2f" % prob if isinstance(prob, (int, float)) else "prob=-")
    parts.append("light=%s" % (serial.get("light") or "NONE"))
    parts.append("agree=%s" % ("Y" if serial.get("agree") else "N"))
    parts.append("gated=%s" % (serial.get("gated") or 0))
    scene = serial.get("scene") or {}
    parts.append("dots=%s" % (scene.get("dots") or 0))
    parts.append("temp=%.1f" % serial["temp"] if isinstance(serial.get("temp"), (int, float)) else "temp=-")
    parts.append("loops=%s" % (serial.get("loops") or 0))
    parts.append("sent=%s" % (serial.get("sent") or 0))
    fl = serial.get("frame_light")
    fr = serial.get("frame_route")
    if fl and fr:
        parts.append("tx=[%s | %s]" % (fl, fr))
    if cap is not None:
        parts.append("took=%sms" % cap)
    return "  ".join(parts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-H", "--host", default="10.182.89.1")
    ap.add_argument("-n", "--count", type=int, default=5)
    ap.add_argument("-w", "--watch", type=float, default=0.0, help="连续观察秒数")
    ap.add_argument("-p", "--period", type=float, default=0.5)
    ap.add_argument("--no-save", action="store_true")
    args = ap.parse_args()

    ip = args.host
    print("target host: %s" % ip)

    try:
        get(ip, "/serial", timeout=3.0)
    except Exception as e:
        print("camera unreachable: %s" % e)
        print("check: is the camera powered on? same network? try -H <ip>")
        return 1

    try:
        cap = get(ip, "/capture", timeout=15.0)
        print("capture ok: digit=%s prob=%s light=%s" % (
            cap.get("digit"), cap.get("prob"), cap.get("light")))
    except Exception as e:
        print("capture failed: %s" % e)

    try:
        serial = get(ip, "/serial")
        print("serial: dev=%s open=%s frames_sent=%s" % (
            serial.get("dev"), serial.get("open"), serial.get("sent")))
    except Exception as e:
        print("serial status failed: %s" % e)

    if args.watch > 0:
        end = time.time() + args.watch
        i = 0
        while time.time() < end:
            i += 1
            try:
                s = get(ip, "/serial")
                print("[%5.1fs] %s" % (args.watch - (end - time.time()), line_of(s)))
            except Exception as e:
                print("loop error: %s" % e)
            time.sleep(args.period)
    else:
        for i in range(args.count):
            try:
                s = get(ip, "/serial")
                t0 = time.time()
                c = get(ip, "/capture", timeout=15.0)
                took = int((time.time() - t0) * 1000)
                print("[%d] %s" % (i + 1, line_of(s, took)))
                if not args.no_save:
                    try:
                        path = save_shot(ip, "%02d" % (i + 1))
                        print("    saved %s" % path)
                    except Exception as e:
                        print("    save failed: %s" % e)
            except Exception as e:
                print("[%d] error: %s" % (i + 1, e))
    return 0


if __name__ == "__main__":
    sys.exit(main())

