#!/bin/sh
# watchdemo.sh - 数字 demo 看门狗：进程没了就拉起来
# 开机 8 秒时相机可能还没就绪，demo 会读超时退出，所以需要它

DEMO=/root/cam_digit_demo/main.py
LOG=/tmp/demo.log
N=0

while [ $N -lt 30 ]; do
    sleep 10
    if ps 2>/dev/null | grep -q "[c]am_digit_demo/main.py"; then
        continue
    fi
    N=$((N + 1))
    echo "[$(date +%H:%M:%S)] watchdog: demo 不在，第 $N 次重启" >> /tmp/watchdemo.log
    # 别的程序占着相机就先停
    for p in $(ps 2>/dev/null | grep "[w]eb_test.py" | awk '{print $1}'); do
        kill -TERM "$p" 2>/dev/null
    done
    cd /root
    setsid python3 "$DEMO" >> "$LOG" 2>&1 < /dev/null &
done
