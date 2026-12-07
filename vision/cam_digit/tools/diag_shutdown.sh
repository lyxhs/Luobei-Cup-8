#!/bin/sh
# 相机自己关机/重启的排查脚本。用法：
#   sh /root/diag_shutdown.sh          # 拷到相机 /root/ 跑一遍，把输出发回来
# 重点看三处：uptime（是否被动重启过）、温度、供电/热/内存相关日志。

echo "===== 1. 运行时长（若只有几分钟，说明确实重启过）"
uptime
echo
echo "===== 2. 开机次数/历史启动记录"
cat /proc/uptime
ls -l /var/log/messages /var/log/wtmp 2>/dev/null
echo
echo "===== 3. 温度/电压"
for z in /sys/class/thermal/thermal_zone*; do
  [ -e "$z/temp" ] && echo "$z $(cat $z/type 2>/dev/null) $(cat $z/temp)"
done
echo
echo "===== 4. 内核日志里的异常（掉电/过热/内存不足/看门狗）"
dmesg | grep -iE "thermal|brown|under.?volt|power|oom|out of memory|watchdog|panic|sd |mmc" | tail -40
echo
echo "===== 5. 内存"
free -m 2>/dev/null || cat /proc/meminfo | head -5
echo
echo "===== 6. 最近一次异常重启的痕迹"
dmesg | head -30
echo
echo "===== 7. 当前进程"
for p in /proc/[0-9]*; do
  printf "%s %s\n" "${p#/proc/}" "$(cat $p/comm 2>/dev/null)"
done
