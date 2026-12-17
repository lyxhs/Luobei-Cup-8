#!/bin/sh
# 在相机上切换视觉程序。相机同一时间只认一个进程，切之前必须停干净，
# 否则 VI 会卡住，只能断电重启。
#   sh vision_switch.sh mine|web|stop|status
#   mine   我的红绿灯程序，协议 AA 55 LEN CMD DATA CRC8（6 字节）
#   web    队里的数字识别程序，同样走 AA 55 LEN CMD DATA CRC8（6 字节）
#   stop   只停不起
#   status 看看现在谁在跑

MINE=/root/mine_main.py
WEB=/root/web_test.py

pids_of() {
    ps w 2>/dev/null | grep -F "$1" | grep -v grep | awk '{print $1}'
}

stop_pat() {
    for pid in $(pids_of "$1"); do
        echo "  SIGTERM $pid ($1)"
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
    echo "  等了 12 秒还没退干净：多半是卡在相机驱动里（D 状态），kill -9 也没用"
    echo "  处理办法：把相机 USB 拔掉 5 秒再插回（或断电），然后重新跑本脚本"
    return 1
}

do_stop() {
    echo "停当前视觉程序"
    stop_pat "$MINE"
    stop_pat "$WEB"
    if ! wait_gone; then
        echo "没停干净，不往下走"
        return 1
    fi
    echo "停定时拍照，它也会来抢相机"
    [ -x /etc/init.d/S98timelapse ] && sh /etc/init.d/S98timelapse stop 2>/dev/null
    command -v pkill >/dev/null 2>&1 && pkill -f timelapse.py 2>/dev/null
    sleep 1
    return 0
}

# 相机刚上电或上一个进程刚退时，camera.Camera() 有概率抢不到 VI，
# 报 vi_sdk_enable_chn NG 然后 SIGSEGV。这种崩是概率性的，重起一次就好，
# 所以这里自动重试，最多 3 次。
start_with_retry() {
    prog=$1
    log=$2
    marker=$3
    tries=1
    while [ $tries -le 3 ]; do
        cd /root && nohup python3 -u "$prog" > "$log" 2>&1 &
        pid=$!
        i=0
        ok=0
        while [ $i -lt 24 ]; do            # 最多等 12 秒
            sleep 0.5
            if grep -q "$marker" "$log" 2>/dev/null; then
                ok=1
                break
            fi
            kill -0 "$pid" 2>/dev/null || break
            i=$((i + 1))
        done
        if [ $ok -eq 1 ]; then
            echo "  起来了（第 $tries 次，pid $pid）"
            return 0
        fi
        if kill -0 "$pid" 2>/dev/null; then
            echo "  第 $tries 次卡住了（相机没初始化完），杀掉重试"
            kill "$pid" 2>/dev/null
            sleep 3
            if kill -0 "$pid" 2>/dev/null; then
                echo "  进程杀不掉：卡在相机驱动里了（D 状态），只能断电重插"
                return 1
            fi
        else
            echo "  第 $tries 次启动崩了：相机 VI 没抢到"
            grep -a -e "vi_sdk_enable_chn" -e "SIGSEGV" "$log" 2>/dev/null | head -2
            sleep 3
        fi
        tries=$((tries + 1))
    done
    echo "  连试 3 次都没起来，看 $log"
    return 1
}

case "$1" in
mine)
    do_stop || exit 1
    echo "起 mine: $MINE"
    start_with_retry "$MINE" /tmp/mine.log "已打开"
    echo "--- /tmp/mine.log ---"
    tail -12 /tmp/mine.log 2>/dev/null || echo "  没有日志，可能没起来"
    ;;
web)
    do_stop || exit 1
    echo "起 web: $WEB"
    start_with_retry "$WEB" /tmp/web.log "listening on uart"
    echo "--- /tmp/web.log ---"
    tail -12 /tmp/web.log 2>/dev/null || echo "  没有日志，可能没起来"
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
