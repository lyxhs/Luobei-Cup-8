# 视觉识别模块（vision）

灯牌颜色识别 / 数字识别，C++17 + OpenCV。

## 这个模块是干啥的

输入一张图片（或摄像头画面），输出：
1. **灯牌颜色**：红 / 黄 / 绿 / 灭
2. **数字**：（开发中）8x8 点阵显示的数字
3. 可选：通过**串口**把结果发给电控 STM32

## 文件说明

| 文件 | 作用 |
|------|------|
| `include/light_board_recognizer.h`<br>`src/light_board_recognizer.cpp` | 灯牌颜色识别（红/黄/绿） |
| `include/digit_recognizer.h`<br>`src/digit_recognizer.cpp` | 数字识别（开发中） |
| `include/serial_sender.h`<br>`src/serial_sender.cpp` | 串口发送（对接电控） |
| `src/main.cpp` | 程序入口（识别 + 可选串口发送） |
| `CMakeLists.txt` | 编译配置 |

## 怎么编译

```bash
cd vision
mkdir -p build && cd build
cmake .. && make -j4
```

## 怎么测试（不需要摄像头！）

程序直接读**图片文件**，没接摄像头也能调：

```bash
./rm_vision 你的图片.png
```

输出示例：
```
灯牌颜色: GREEN
数字识别: 0 个
```

## 怎么对接电控（串口）

```bash
./rm_vision 你的图片.png /dev/ttyUSB0
```

通信协议：`0xAA <数据> 0x55`
- `0x01` 红 / `0x02` 黄 / `0x03` 绿 / `0x00` 灭

## 版本记录

### VERSION 1.0.0  (2026-11-19)
##### 作者：zephyr3185ovo
##### 内容：
1. 灯牌颜色识别（红 / 黄 / 绿），实测 5 张样本全对
2. 串口发送模块（对接电控）
3. 数字识别框架（开发中）

##### 注意：
- 颜色阈值：点亮像素 S>80 且 V>120；红 H<=12 或 >=168，黄 12~52，绿 52~100
- 数字识别目前为空壳
