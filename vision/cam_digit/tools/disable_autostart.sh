#!/bin/sh
# 关闭/恢复开机自启（给需要自己测试的同学用）
#
#   sh disable_autostart.sh off     关掉自启并停掉正在跑的进程
#   sh disable_autostart.sh on      恢复自启（下次开机生效）
#
# 注意：停进程必须用 SIGTERM。kill -9 会把相机的 VI 卡死，之后只能断电重启。

case "$1" in
  off)
    for f in /etc/init.d/S99web_test /etc/init.d/S98timelapse; do
      [ -f "$f" ] && mv "$f" "$f.off" && echo "disabled $f"
    done
    for p in /proc/[0-9]*; do
      pid=${p#/proc/}
      cmd=$(cat "$p/cmdline" 2>/dev/null | tr "\0" " ")
      case "$cmd" in
        *web_test.py*|*timelapse.py*)
          kill -TERM "$pid" && echo "stopped $pid ($cmd)"
          ;;
      esac
    done
    sleep 3
    echo "done. 相机的相机/串口/TPU 现在都空出来了。"
    ;;
  on)
    for f in /etc/init.d/S99web_test.off /etc/init.d/S98timelapse.off; do
      [ -f "$f" ] && mv "$f" "${f%.off}" && echo "enabled ${f%.off}"
    done
    echo "done. 下次开机会自动启动；想立刻跑就执行 sh /root/startvision.sh"
    ;;
  *)
    echo "usage: $0 {off|on}"
    ;;
esac
