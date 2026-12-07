#!/bin/sh
# 关闭/恢复开机自启
#
#   sh disable_autostart.sh off     关掉自启并停掉正在跑的进程
#   sh disable_autostart.sh on      恢复自启（下次开机生效）
#   sh disable_autostart.sh status  看当前状态
#
# 注意：这台机器的 /etc/init.d/rcS 用 S??* 通配启动，改成 .off 后缀照样会被匹配
# （实测进程表里抓到过 `{S98timelapse.of} /bin/sh ... start`）。
# 所以这里是把文件**移出** /etc/init.d/，不是改名。
#
# 另外：停进程必须用 SIGTERM。kill -9 会把相机的 VI 卡死，之后只能断电重启。

BAK=/root/boot_disabled
ITEMS="S99web_test S98timelapse"

case "$1" in
  off)
    mkdir -p $BAK
    for f in $ITEMS; do
      if [ -f /etc/init.d/$f ]; then
        mv /etc/init.d/$f $BAK/$f.off && echo "moved: /etc/init.d/$f -> $BAK/$f.off"
      fi
      # 之前如果被改过名，顺手一起搬走
      if [ -f /etc/init.d/$f.off ]; then
        mv /etc/init.d/$f.off $BAK/$f.off && echo "moved: /etc/init.d/$f.off -> $BAK/$f.off"
      fi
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
    echo "done. 相机、串口、NPU 现在都空出来了。"
    ;;
  on)
    for f in $ITEMS; do
      if [ -f $BAK/$f.off ]; then
        cp $BAK/$f.off /etc/init.d/$f && chmod +x /etc/init.d/$f && echo "restored: /etc/init.d/$f"
      fi
    done
    echo "done. 下次开机会自动启动；想立刻跑就执行 sh /root/startvision.sh"
    ;;
  status)
    for f in $ITEMS; do
      if [ -f /etc/init.d/$f ]; then
        echo "$f: 自启开启"
      elif [ -f $BAK/$f.off ]; then
        echo "$f: 自启关闭（在 $BAK/$f.off）"
      else
        echo "$f: 找不到"
      fi
    done
    ps | grep -E 'python3 .*(web_test|timelapse)' | grep -v grep || echo "（当前没有识别进程在跑）"
    ;;
  *)
    echo "usage: $0 {off|on|status}"
    ;;
esac
