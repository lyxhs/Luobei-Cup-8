#!/bin/bash
# 在电脑上跑，把 demo 和自启脚本推到相机上装好
H=10.182.89.1
SSHO="-o ConnectTimeout=6 -o StrictHostKeyChecking=no"
S() { sshpass -p root ssh $SSHO root@$H "$@"; }
W=/mnt/c/Users/29701/Documents/deepseek-harness/default-workspace
D=work/Luobei-Cup-8

if ! S 'true' 2>/dev/null; then
  echo "相机连不上（10.182.89.1:22）"; exit 1
fi

S 'mkdir -p /root/cam_digit_demo /root/models/336785'
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/main.py" root@$H:/root/cam_digit_demo/main.py && echo "UP main.py"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/model_336785.mud" root@$H:/root/cam_digit_demo/model_336785.mud && echo "UP model_336785.mud"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/model_336785.cvimodel" root@$H:/root/cam_digit_demo/model_336785.cvimodel && echo "UP model_336785.cvimodel"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/model_336785.mud" root@$H:/root/models/336785/model_336785.mud && echo "UP /root/models/336785/mud"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/model_336785.cvimodel" root@$H:/root/models/336785/model_336785.cvimodel && echo "UP /root/models/336785/cvimodel"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/tools/startdemo.sh" root@$H:/root/startdemo.sh && echo "UP startdemo.sh"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/tools/watchdemo.sh" root@$H:/root/watchdemo.sh && echo "UP watchdemo.sh"
sshpass -p root scp $SSHO -q "$W/$D/vision/cam_digit_demo/tools/S99cam_digit_demo" root@$H:/etc/init.d/S99cam_digit_demo && echo "UP S99cam_digit_demo"
S 'chmod +x /etc/init.d/S99cam_digit_demo /root/startdemo.sh /root/watchdemo.sh'

# 网页服务先让位（两个都会抢相机）
S 'if [ -f /etc/init.d/S99web_test ]; then mv /etc/init.d/S99web_test /root/disabled_S99web_test && echo "已把 S99web_test 移到 /root/disabled_S99web_test"; fi'
S 'ls -l /etc/init.d/S99cam_digit_demo /root/startdemo.sh /root/cam_digit_demo/main.py; ls /root/models/336785/'

echo "== 立刻试跑一次"
S 'sh /root/startdemo.sh'
sleep 3
S 'grep -a -m3 -E "模型|串口" /tmp/demo.log'
