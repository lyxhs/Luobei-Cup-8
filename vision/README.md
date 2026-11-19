# 视觉识别模块（vision）

> 这是**视觉组**的识别代码：用 OpenCV 处理摄像头/图片，识别灯牌颜色和数字，可通过串口发给电控 STM32。

## 这个模块是干啥的

输入一张图片（或摄像头画面），输出：
1. **灯牌颜色**：红 / 黄 / 绿 / 灭
2. **数字**：（开发中）8x8 点阵显示的数字
3. 可选：通过**串口**把结果发给电控

## 文件夹结构 / 每个文件的作用

| 文件 | 作用 | 状态 |
|------|------|------|
| `include/light_board_recognizer.h`<br>`src/light_board_recognizer.cpp` | **灯牌颜色识别**（红/黄/绿） | ✅ 可用 |
| `include/digit_recognizer.h`<br>`src/digit_recognizer.cpp` | **数字识别**（8x8 点阵网格检测） | 🔧 开发中 |
| `include/serial_sender.h`<br>`src/serial_sender.cpp` | **串口发送**（对接电控） | ✅ 可用 |
| `src/main.cpp` | 程序入口（图片模式 / 摄像头模式） | ✅ 可用 |
| `CMakeLists.txt` | 编译配置 | — |

## 怎么编译

```bash
cd vision
mkdir -p build && cd build
cmake .. && make -j4
```

## 怎么用

### 图片模式（不用摄像头）
```bash
./rm_vision 你的图片.png
```
输出示例：
```
灯牌颜色: GREEN
数字识别: 0 个
```

### 摄像头模式（实时）
```bash
./rm_vision camera
```
> 前提：摄像头已用 usbipd 透传成 `/dev/video0`。

### 串口发送（对接电控）
```bash
./rm_vision 你的图片.png /dev/ttyUSB0
```
通信协议：`0xAA <数据> 0x55`
- `0x01` 红 / `0x02` 黄 / `0x03` 绿 / `0x00` 灭

## 版本记录

### VERSION 1.2.0  (2026-11-19)
##### 作者：zephyr3185ovo
##### 内容：
1. 数字识别加入「模板匹配」，成功识别数字 2
2. main 输出实际识别到的数字
3. 去掉霍夫圆，改用简单方法（找板子 -> 切 8x8 -> 看红不红）

### VERSION 1.1.0  (2026-11-19)
##### 作者：zephyr3185ovo
##### 内容：
1. 新增摄像头实时模式（`./rm_vision camera`）
2. 数字识别新增 8x8 网格检测（霍夫圆 + 聚类）
3. 统一各文件版本号、补全注释

### VERSION 1.0.0  (2026-11-19)
##### 作者：zephyr3185ovo
##### 内容：
1. 灯牌颜色识别（红/黄/绿），实测 5 张样本全对
2. 串口发送模块（对接电控）
3. 数字识别框架
