# 视觉识别模块（vision）

灯牌颜色识别 / 数字识别，C++17 + OpenCV。

## 版本记录

### VERSION 1.0.0  (2026-11-19)
##### 作者：zephyr3185ovo
##### 内容：
1. 新增灯牌颜色识别（红 / 黄 / 绿）
2. 新增数字识别框架（开发中）

##### 注意：
- 颜色阈值：点亮像素 S>80 且 V>120
- 红 H<=12 或 H>=168；黄 12~52；绿 52~100
- 数字识别目前为空壳，待完善（目标：8x8 点阵读数字）

## 模块
- `LightBoardRecognizer::recognizeColor()` —— 返回 "RED"/"YELLOW"/"GREEN"/"NONE"
- `DigitRecognizer::recognize()` —— 8x8 点阵数字识别（开发中）

## 编译
```bash
cd vision && mkdir -p build && cd build
cmake .. && make -j4
./rm_vision <图片路径>
```
