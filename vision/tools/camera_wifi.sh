#!/bin/sh
# MaixCAM WiFi 开关（降温用）。在相机上执行：
#   sh camera_wifi.sh off     关闭 WiFi，重启后仍关闭
#   sh camera_wifi.sh on      恢复 WiFi（重启后生效）
#   sh camera_wifi.sh status  看当前状态
#
# 原理：/etc/init.d 下 S??* 会被 rcS 通配启动，改 .off 后缀没用，必须移出目录。
# S25wifimod 加载 AIC8800 WiFi 驱动，S30wifi 在 /boot/wifi.sta 存在时启动 wpa_supplicant。
# 移走这两个脚本后开机不加载 WiFi 驱动、不启动扫描。

DISABLED=/root/boot_disabled

case "$1" in
  off)
    mkdir -p "$DISABLED"
    [ -e /etc/init.d/S25wifimod ] && mv /etc/init.d/S25wifimod "$DISABLED/S25wifimod"
    [ -e /etc/init.d/S30wifi ] && mv /etc/init.d/S30wifi "$DISABLED/S30wifi"
    killall wpa_supplicant 2>/dev/null
    ifconfig wlan0 down 2>/dev/null
    # 当前会话立刻省电：按依赖顺序卸载 WiFi 驱动（重启后本来就不会加载）
    for m in 8733bs aic8800_fdrv aic8800_bsp cfg80211; do
      rmmod "$m" 2>/dev/null
    done
    echo "WiFi 已关闭：已移走 S25wifimod / S30wifi，当前 wpa_supplicant 已停、驱动已尝试卸载"
    ;;
  on)
    [ -e "$DISABLED/S25wifimod" ] && mv "$DISABLED/S25wifimod" /etc/init.d/S25wifimod
    [ -e "$DISABLED/S30wifi" ] && mv "$DISABLED/S30wifi" /etc/init.d/S30wifi
    echo "WiFi 启动脚本已恢复，重启后生效"
    ;;
  status)
    if [ -e /etc/init.d/S25wifimod ]; then echo "S25wifimod: 启用"; else echo "S25wifimod: 已停用"; fi
    if [ -e /etc/init.d/S30wifi ]; then echo "S30wifi: 启用"; else echo "S30wifi: 已停用"; fi
    ps w 2>/dev/null | grep -E "[w]pa_supplicant" || echo "wpa_supplicant: 未运行"
    ifconfig wlan0 2>/dev/null | head -1 || echo "wlan0: 不存在"
    ;;
  *)
    echo "用法: sh $0 {off|on|status}"
    ;;
esac
