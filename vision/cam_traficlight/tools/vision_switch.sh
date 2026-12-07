#!/bin/sh
# MaixCAM 视觉程序切换脚本
# 相机同一时间只能有一个进程用，切之前必须先停干净，否则 VI 会挂（只能断电重启）
#
# 用法：sh vision_switch.sh mine|web|stop|status
#   mine   = 我的红绿灯程序（/root/mine_main.py，新协议 AA 55 LEN CMD DATA CRC8）
#   web    = 队里的数字识别程序（/root/web_test.py，旧协议 AA <code> 55）
#   stop   = 只停，不起
#   status = 看现在谁在跑

MINE=/root/mine_main.py
WEB=/root/web_test.py

pids_of() {
    ps w 2>/dev/null | grep -F "$1" | grep -v grep | awk '{print $1}'
}

stop_pat() {
    for pid in $(pids_of "$1"); do
        echo "  SIGTERM $pid  ($1)"
        kill "$pid" 2>/dev/null
    done
}

wait_gone() {
    i=0
    while [ $i -lt 12 ]; do
        if [ -z "$(pids_of "$MINE")" ] && [ -z "$(pids_of "$WEB")" ]; then
            return 0
        fi
        sleep 1
        i=$((i + 1))
    done
    echo "  ⚠ 12 秒还没退干净。别用 kill -9，会让相机 VI 卡死，只能断电"
    return 1
}

do_stop() {
    echo "== 停当前视觉程序 =="
    stop_pat "$MINE"
    stop_pat "$WEB"
    if ! wait_gone; then
        echo "== 没停干净，不往下走 =="
        return 1
    fi
    echo "== 停定时拍照（timelapse 会抢相机）=="
    [ -x /etc/init.d/S98timelapse ] && sh /etc/init.d/S98timelapse stop 2>/dev/null
    command -v pkill >/dev/null 2>&1 && pkill -f timelapse.py 2>/dev/null
    sleep 1
    return 0
}

case "$1" in
mine)
    do_stop || exit 1
    echo "== 起我的：$MINE =="
    cd /root && nohup python3 -u "$MINE" > /tmp/mine.log 2>&1 &
    sleep 8
    echo "--- /tmp/mine.log（前 12 行）---"
    tail -12 /tmp/mine.log 2>/dev/null || echo "  (没有日志，可能没起来)"
    ;;
web)
    do_stop || exit 1
    echo "== 起队里的：$WEB =="
    cd /root && nohup python3 -u "$WEB" > /tmp/web.log 2>&1 &
    sleep 8
    echo "--- /tmp/web.log（前 12 行）---"
    tail -12 /tmp/web.log 2>/dev/null || echo "  (没有日志，可能没起来)"
    ;;
stop)
    do_stop
    ;;
status)
    echo "mine     : $(pids_of "$MINE")"
    echo "web      : $(pids_of "$WEB")"
    echo "timelapse: $(pids_of timelapse.py)"
    ;;
*)
    echo "用法: sh $0 mine|web|stop|status"
    ;;
esac
