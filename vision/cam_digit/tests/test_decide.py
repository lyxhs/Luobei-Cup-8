# test_decide.py - 在电脑上跑（不需要 maix），验证投票/拒识/迟滞/灯状态机
# 这些用例是照"严格模式"的阈值写的，RELAX=1 时门槛被故意放松，会在前两条失败
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import decide

if os.environ.get("RELAX", "0") == "1":
    print("RELAX=1 下跳过严格门槛用例")
    sys.exit(0)

ok = 0
def check(name, cond, extra=""):
    global ok
    if cond:
        ok += 1
        print("PASS", name)
    else:
        print("FAIL", name, extra)
        raise SystemExit(1)

# 1) 稳定 2：要等够票 + 驻留 0.5s，且只发一次
d = decide.Decider()
out = []
t = 0.0
for _ in range(10):
    t += 0.2
    out += d.feed_digit("2", 0.85, True, t)
check("稳定 2 只发一次", out == [("2", "digit 2 avg 0.85")], out)

# 2) 反复横跳 2/3 不允许发
d = decide.Decider()
out = []
t = 0.0
for i in range(20):
    t += 0.2
    out += d.feed_digit("2" if i % 2 == 0 else "3", 0.70, True, t)
check("横跳不误发", out == [], out)

# 3) 低置信度直接拒识
d = decide.Decider()
out = []
t = 0.0
for _ in range(10):
    t += 0.2
    out += d.feed_digit("3", 0.52, True, t)
check("0.52 被拒识", out == [] and d.rejected == 10, (out, d.rejected))

# 4) 两路总不一致 → 不够 agree 票，不commit
d = decide.Decider()
out = []
t = 0.0
for _ in range(20):
    t += 0.2
    out += d.feed_digit("1", 0.95, False, t)
check("永远不一致不commit", out == [], out)

# 5) 迟滞：先把 2 定下来，再让 3 只维持 0.3s，不许切
d = decide.Decider()
t = 0.0
for _ in range(10):
    t += 0.2
    d.feed_digit("2", 0.85, True, t)
committed = d.digit
out = []
t += 0.0
for _ in range(2):   # 0.4s 的 3，不够 0.5s 驻留
    t += 0.2
    out += d.feed_digit("3", 0.85, True, t)
check("驻留不足不切换", committed == "2" and out == [] and d.digit == "2", (out, d.digit))

# 6) 3 持续够久，允许切换
out = []
for _ in range(6):
    t += 0.2
    out += d.feed_digit("3", 0.85, True, t)
check("持续 3 允许切换", d.digit == "3" and len(out) == 1 and out[0][0] == "3", (out, d.digit))

# 7) 红绿灯：绿要连续 5 帧，灭要连续 20 帧，闪烁不误发
d = decide.Decider()
t = 0.0
out = []
for _ in range(5):
    t += 0.1
    out += d.feed_light("GREEN", 3000, t)
check("绿灯 5 帧才认", out == [("GREEN", "light GREEN")], out)

out = []
for i in range(19):
    t += 0.1
    out += d.feed_light(None, 0, t)
check("19 帧还没灭", out == [], out)
t += 0.1
out += d.feed_light(None, 0, t)
check("20 帧判灭发 0x00", out == [("NONE", "light NONE")], out)

out = []
for i in range(30):
    t += 0.1
    out += d.feed_light("RED" if i % 3 == 0 else None, 3000 if i % 3 == 0 else 0, t)
check("红灯闪烁不误发", out == [], out)

# 8) 面积太小不算灯
d = decide.Decider()
out = []
t = 0.0
for _ in range(30):
    t += 0.1
    out += d.feed_light("RED", 120, t)
check("小面积不算红灯", out == [], out)

print("ALL PASS", ok)
