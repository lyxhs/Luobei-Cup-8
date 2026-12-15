#!/bin/sh
# 用 ST-Link (SWD) 读固件里的视觉串口观测口，判断视觉有没有在发数据。
#
# 用法:
#   sh tools/stlink_vision.sh                 # 读全部观测口
#   sh tools/stlink_vision.sh --start-off     # 停发 start（运行时开关写 0）
#   sh tools/stlink_vision.sh --start-on      # 恢复发 start（写 1）
#   sh tools/stlink_vision.sh path/to/x.elf   # 指定 ELF（必须和烧进去的固件一致）
#
# 注意:
#   - 需要 ST-Link 接在板子的 SWD 口，板子上电。
#   - 读的时候会短暂 halt 一下内核，读完自动 resume；车最好架空。
#   - 用 CubeIDE 自带的 OpenOCD/GDB，路径自动找。

set -e

ROOT=$(cd "$(dirname "$0")/.." && pwd)
ELF="$ROOT/cmake-build-debug/Luobei-Cup-8.elf"
WRITE_VAL=""

case "$1" in
    --start-off) WRITE_VAL=0 ;;
    --start-on)  WRITE_VAL=1 ;;
    "")          ;;
    *)           ELF="$1" ;;
esac

if [ ! -f "$ELF" ]; then
    echo "找不到 ELF: $ELF"
    echo "先在 CLion/CMake 里编译，或把烧录时用的 ELF 路径传进来"
    exit 1
fi

APP=/Applications/STM32CubeIDE.app
OCD=$(find "$APP" -type f -name openocd 2>/dev/null | head -1)
GDB=$(find "$APP" -type f -name arm-none-eabi-gdb 2>/dev/null | head -1)
SCRIPTS=$(find "$APP" -type d -name st_scripts -path "*openocd*" 2>/dev/null | head -1)

if [ -z "$OCD" ] || [ -z "$GDB" ] || [ -z "$SCRIPTS" ]; then
    echo "没找到 CubeIDE 自带的 openocd/gdb/scripts，检查 STM32CubeIDE 安装路径"
    exit 1
fi

LOG=$(mktemp /tmp/ocd_vision.XXXXXX)
"$OCD" -s "$SCRIPTS" \
    -f interface/stlink-dap.cfg \
    -f target/stm32f1x.cfg \
    -c "adapter speed 240; reset_config none separate; init" \
    > "$LOG" 2>&1 &
OCD_PID=$!

cleanup() {
    kill "$OCD_PID" 2>/dev/null || true
    rm -f "$LOG"
}
trap cleanup EXIT INT TERM

# 等 OpenOCD 起来
n=0
while [ $n -lt 30 ]; do
    if grep -q "Listening on port 3333" "$LOG" 2>/dev/null; then
        break
    fi
    sleep 0.2
    n=$((n + 1))
done
if ! grep -q "Listening on port 3333" "$LOG" 2>/dev/null; then
    echo "OpenOCD 没起来，日志："
    tail -20 "$LOG"
    exit 1
fi

# 运行时写 start 开关
if [ -n "$WRITE_VAL" ]; then
    "$GDB" -batch -q "$ELF" \
        -ex "set pagination off" \
        -ex "set confirm off" \
        -ex "target extended-remote localhost:3333" \
        -ex "set var Vis_Start_En_Val = $WRITE_VAL" \
        -ex "printf \"Vis_Start_En_Val = %d\n\", Vis_Start_En_Val" \
        -ex "detach" \
        -ex "quit" 2>&1 | grep -v -E "Reading symbols|^warning:|^0x[0-9a-f]+ in " || true
    if [ "$WRITE_VAL" = "0" ]; then
        echo "已停发 start；现在读原始字节看 RX 还涨不涨。恢复用: sh tools/stlink_vision.sh --start-on"
    else
        echo "已恢复发 start"
    fi
    exit 0
fi

# 读变量
"$GDB" -batch -q "$ELF" \
    -ex "set pagination off" \
    -ex "set confirm off" \
    -ex "target extended-remote localhost:3333" \
    -ex "printf \"%-24s %d\n\",   \"Vis_Digit_Val\",    Vis_Digit_Val" \
    -ex "printf \"%-24s %d\n\",   \"Vis_Color_Val\",    Vis_Color_Val" \
    -ex "printf \"%-24s %u\n\",   \"Vis_Frames_Val\",   Vis_Frames_Val" \
    -ex "printf \"%-24s %d\n\",   \"Vis_Alive_Val\",    Vis_Alive_Val" \
    -ex "printf \"%-24s %u\n\",   \"Vis_Bytes_Val\",    Vis_Bytes_Val" \
    -ex "printf \"%-24s %u\n\",   \"Vis_Irq_Val\",      Vis_Irq_Val" \
    -ex "printf \"%-24s %u\n\",   \"Vis_CrcErr_Val\",   Vis_CrcErr_Val" \
    -ex "printf \"%-24s %u\n\",   \"Vis_ErrMask_Val\",  Vis_ErrMask_Val" \
    -ex "printf \"%-24s %d\n\",   \"Route_Src_Val\",    Route_Src_Val" \
    -ex "printf \"%-24s %d\n\",   \"Route_Val\",        Route_Val" \
    -ex "printf \"%-24s %d\n\",   \"choose_way\",       choose_way" \
    -ex "printf \"%-24s %d\n\",   \"Light_Hold_Val\",   Light_Hold_Val" \
    -ex "printf \"%-24s %d\n\",   \"Rc_Mode_Val\",      Rc_Mode_Val" \
    -ex "printf \"%-24s %d\n\",   \"Rc_Alive_Val\",     Rc_Alive_Val" \
    -ex "printf \"%-24s %d\n\",   \"Task_State_Val\",   Task_State_Val" \
    -ex "printf \"%-24s %d\n\",   \"Task_Phase_Val\",   Task_Phase_Val" \
    -ex "printf \"%-24s %d\n\",   \"Gray_Choice_Val\",  Gray_Choice_Val" \
    -ex "printf \"wheel_rpm:  \"" \
    -ex "p wheel_rpm" \
    -ex "printf \"Motor_Speed: \"" \
    -ex "p Motor_Speed" \
    -ex "printf \"Output:      \"" \
    -ex "p Output" \
    -ex "printf \"%-24s %u\n\",   \"Vis_Raw_Count\",    Vis_Raw_Count" \
    -ex "printf \"最近 64 字节（旧 -> 新）:\n\"" \
    -ex "x/64xb Vis_Raw_Buf" \
    -ex "detach" \
    -ex "quit" 2>&1 | grep -v -E "Reading symbols|^warning:|^0x[0-9a-f]+ in " || true

cat <<'EOF'

判读：
  Vis_Irq_Val = 0                      板上 RX 没有任何电平跳变（线/口/相机没发）
  Vis_Bytes_Val 在涨、Vis_Frames_Val 不涨  有字节但解不出帧（4 字节协议/波特率/CRC）
  Vis_Frames_Val 在涨                  板子收到了有效 0x22/0x23 帧
  Vis_Digit_Val = 1/2/3               收到路线号（0=没有；被 TakeDigit 取走后也会变 0）
  Route_Src_Val: 0=还在等路线 1=按视觉选路 2=超时回退
  Route_Val / choose_way               最终实际走的路线号
  Vis_Start_En_Val                     1=发 start 0=停发（--start-off/--start-on 改）
  Vis_Raw_Buf                          最近 64 个原始字节（旧->新），直接看帧格式
EOF