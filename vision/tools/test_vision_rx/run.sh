#!/bin/sh
# 编译并运行视觉串口接收端自测
# 依赖：gcc（WSL / Linux / macOS 都行；Windows 可用 MinGW）
set -e
cd "$(dirname "$0")"

gcc -std=c99 -O1 -Wall -Wextra -Wno-unused-parameter \
    -I. -I../../../bsp -I../../../components -I../../../application \
    ../../../bsp/bsp_vision_uart.c \
    ../../../components/components_vision.c \
    stub_hal.c test_vision.c \
    -o test_vision_rx

./test_vision_rx
