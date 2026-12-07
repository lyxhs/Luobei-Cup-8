#!/bin/sh
# startvision.sh - restart the vision web service exactly once, releasing the camera properly.
# MaixPy must exit gracefully on MaixCAM, otherwise the video hardware stays initialized
# and the next process can never open the camera again (vi_event_handler exit).
# so: SIGTERM first, wait for a clean exit, only SIGKILL as a last resort.

WEB=/root/web_test.py
LOG=/tmp/web.log

alive() {
    ps 2>/dev/null | grep -q "[w]eb_test.py"
}

# 1) graceful stop
if alive; then
    for p in $(ps 2>/dev/null | grep "[w]eb_test.py" | awk '{print $1}'); do
        kill -TERM "$p" 2>/dev/null && echo "TERM $p"
    done
    n=0
    while [ $n -lt 10 ]; do
        alive || break
        sleep 1
        n=$((n + 1))
    done
fi

# 2) last resort
if alive; then
    for p in $(ps 2>/dev/null | grep "[w]eb_test.py" | awk '{print $1}'); do
        kill -9 "$p" 2>/dev/null && echo "KILL $p"
    done
    sleep 3
fi

if alive; then
    echo "ERROR: instance still alive, abort (camera would be left initialized)"
    exit 1
fi

# 3) start exactly one
cd /root
setsid python3 "$WEB" > "$LOG" 2>&1 < /dev/null &
echo "started, waiting for camera..."
sleep 12

# 4) health check
N=$(ps 2>/dev/null | grep -c "[w]eb_test.py")
echo "instances=$N"
if [ "$N" -ne 1 ]; then
    echo "ERROR: expected 1 instance, got $N"
    tail -20 "$LOG"
    exit 1
fi

if wget -q -O /tmp/cap.json "http://127.0.0.1:8080/capture?roi=0" 2>/dev/null; then
    echo "HEALTH_OK"
    head -c 300 /tmp/cap.json
    echo ""
else
    echo "HEALTH_FAIL"
    tail -20 "$LOG"
    exit 1
fi
exit 0
