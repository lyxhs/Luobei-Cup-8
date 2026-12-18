#!/bin/sh
# startdemo.sh - 启动数字牌演示程序（一个相机只能给一个程序用，先停掉网页服务）
# 启动后要等它真的产出结果才算成功：日志里出现 "TX AA55"（第一帧串口）或 "box=" 都算，
# 不再只看 "box="（它每 30 帧才打印一次，慢启动时还没等到就被误杀了）。
# 轮询等待最多 30 秒，失败就重试；成功后再挂一个看门狗，进程死了自动拉起来。

DEMO=/root/cam_digit_demo/main.py
LOG=/tmp/demo.log

alive() {
    ps 2>/dev/null | grep -q "[c]am_digit_demo/main.py"
}

good() {
    alive && { grep -q "TX AA55" "$LOG" 2>/dev/null || grep -q "box=" "$LOG" 2>/dev/null; }
}

stop_others() {
    for p in $(ps 2>/dev/null | grep "[w]eb_test.py" | awk '{print $1}'); do
        kill -TERM "$p" 2>/dev/null && echo "TERM web_test $p"
    done
}

stop_demo() {
    for p in $(ps 2>/dev/null | grep "[c]am_digit_demo/main.py" | awk '{print $1}'); do
        kill -TERM "$p" 2>/dev/null
    done
}

stop_others
sleep 2

if good; then
    echo "demo already running"
else
    # 最多试 6 次，每次轮询最多 30 秒看它有没有真的产出结果
    i=0
    while [ $i -lt 6 ]; do
        i=$((i + 1))
        stop_demo
        # 等旧进程真正退出（最多 5 秒），避免新进程和它抢相机
        w=0
        while alive && [ $w -lt 5 ]; do sleep 1; w=$((w + 1)); done
        sleep 1
        cd /root
        setsid python3 "$DEMO" > "$LOG" 2>&1 < /dev/null &
        w=0
        while [ $w -lt 30 ]; do
            sleep 1
            if good; then break; fi
            w=$((w + 1))
        done
        if good; then
            echo "demo started on try $i"
            tail -2 "$LOG"
            break
        fi
        echo "try $i failed, log tail:"
        tail -2 "$LOG"
        sleep 3
    done
fi

# 看门狗：进程没了就拉起来（最多 30 次）
if good && ! ps 2>/dev/null | grep -q "[w]atchdemo.sh"; then
    setsid sh /root/watchdemo.sh > /dev/null 2>&1 < /dev/null &
    echo "watchdog on"
fi
