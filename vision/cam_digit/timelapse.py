"""timelapse.py - 每 10 分钟从本机 web 服务抓一帧存盘（长时间采集）。

注意：MaixCAM 没有 RTC，开机后时钟是 1970，用时间当文件名每天都会撞车。
所以文件名用**递增序号**，序号存在 /root/timelapse/seq.txt 里，重启也不会重头。

存盘：/root/timelapse/seq_000123.jpg
索引：/root/timelapse/index.csv  序号,单调秒,字节数,gated,dots,digit,prob,temp
"""
import json
import os
import time
import urllib.request

OUT = "/root/timelapse"
SEQ_FILE = os.path.join(OUT, "seq.txt")
URL_SNAP = "http://127.0.0.1:8080/snap"
URL_SERIAL = "http://127.0.0.1:8080/serial"
PERIOD = int(os.environ.get("PERIOD", "600"))


def get(url, timeout=6):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return r.read()


def read_seq():
    try:
        with open(SEQ_FILE) as f:
            return int(f.read().strip() or "0")
    except Exception:
        return 0


def write_seq(n):
    with open(SEQ_FILE, "w") as f:
        f.write(str(n))


def main():
    if not os.path.isdir(OUT):
        os.makedirs(OUT)
    idx = os.path.join(OUT, "index.csv")
    if not os.path.exists(idx):
        with open(idx, "w") as f:
            f.write("seq,mono,bytes,gated,dots,digit,prob,temp\n")
    seq = read_seq()
    while True:
        seq += 1
        mono = int(time.time())
        try:
            img = get(URL_SNAP)
            path = os.path.join(OUT, "seq_%06d.jpg" % seq)
            with open(path, "wb") as f:
                f.write(img)
            gated = dots = digit = prob = temp = ""
            try:
                s = json.loads(get(URL_SERIAL).decode("utf-8", "ignore"))
                sc = s.get("scene") or {}
                gated = s.get("gated", "")
                dots = sc.get("dots", "")
                digit = s.get("digit", "")
                prob = s.get("prob", "")
                temp = s.get("temp", "")
            except Exception:
                pass
            with open(idx, "a") as f:
                f.write("%d,%d,%d,%s,%s,%s,%s,%s\n" % (
                    seq, mono, len(img), gated, dots, digit, prob, temp))
            write_seq(seq)
            print("saved", path, len(img), flush=True)
        except Exception as e:
            print("fail", seq, repr(e), flush=True)
        time.sleep(PERIOD)


main()
