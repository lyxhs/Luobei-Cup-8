# serial6_test.py - 对着 1.docx 第五节的对照表逐帧核验（不需要相机）
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import serial6

CASES = [
    ("无灯", serial6.light_frame(None), "AA55012200EF"),
    ("红灯", serial6.light_frame("RED"), "AA55012201E8"),
    ("绿灯", serial6.light_frame("GREEN"), "AA55012202E1"),
    ("黄灯", serial6.light_frame("YELLOW"), "AA55012203E6"),
    ("路线1", serial6.route_frame(1), "AA55012301FD"),
    ("路线2", serial6.route_frame(2), "AA55012302F4"),
    ("路线3", serial6.route_frame(3), "AA55012303F3"),
]

bad = 0
for name, frame, want in CASES:
    got = frame.hex().upper()
    ok = got == want
    bad += 0 if ok else 1
    print(("OK  " if ok else "BAD ") + name + "  " + got + ("   want " + want if not ok else ""))

# 没认到路线时发 00，也得是合法帧
print("未知路线:", serial6.route_frame(None).hex().upper())
print("ALL_OK" if bad == 0 else "MISMATCH %d" % bad)
sys.exit(0 if bad == 0 else 1)
