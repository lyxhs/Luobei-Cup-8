#!/bin/sh
# startdemo.sh - 启动数字牌演示程序（同一个相机只能给一个程序用，先停掉网页服务）

DEMO=/root/cam_digit_demo/main.py
LOG=/tmp/demo.log

alive() {
    ps 2>/dev/null | grep -q "[c]am_digit_demo/main.py"
}

# 1) 先停网页服务，否则它会跟 demo 抢相机
for p in $(ps 2>/dev/null | grep "[w]eb_test.py" | awk '{print $1}'); do
    kill -TERM "$p" 2>/dev/null && echo "TERM web_test $p"
done
sleep 3

# 2) 已经有一个 demo 在跑就不重复起
if alive; then
    echo "demo already running"
    exit 0
fi

# 3) 启动
cd /root
setsid python3 "$DEMO" > "$LOG" 2>&1 < /dev/null &
sleep 6

N=$(ps 2>/dev/null | grep -c "[c]am_digit_demo/main.py")
echo "demo instances=$N"
tail -5 "$LOG"
