#!/bin/sh
# 编译并跑接收端自测。gcc 就行，WSL / Linux / macOS / MinGW 都能编。
set -e
cd "$(dirname "$0")"

gcc -std=c99 -O1 -Wall -Wextra -Wno-unused-parameter \
    -I. -I../../../bsp -I../../../components -I../../../application \
    ../../../bsp/bsp_vision_uart.c \
    ../../../components/components_vision.c \
    stub_hal.c test_vision.c \
    -o test_vision_rx

./test_vision_rx
