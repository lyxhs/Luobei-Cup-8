/**
 * @file    light_board_recognizer.cpp
 * @brief   灯牌颜色识别（红 / 黄 / 绿）实现
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 原理：
 *   1. 转 HSV，取「饱和度高 + 亮度高」的像素（= 点亮的 LED）
 *   2. 按色相 H 把像素分成 红/黄/绿 三档
 *   3. 哪一类像素最多，就是哪种颜色
 */
#include "light_board_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

// 构造函数
LightBoardRecognizer::LightBoardRecognizer() {}

// 析构函数
LightBoardRecognizer::~LightBoardRecognizer() {}

/**
 * @brief 预处理：BGR 图像转 HSV 图像。
 * @param image 输入 BGR 图像。
 * @return HSV 图像。
 */
cv::Mat LightBoardRecognizer::preprocess(const cv::Mat &image) {
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  return hsv;
}

/**
 * @brief 识别灯牌颜色。
 * @param image 输入 BGR 图像。
 * @return "RED" / "YELLOW" / "GREEN" / "NONE"
 */
std::string LightBoardRecognizer::recognizeColor(const cv::Mat &image) {
  // 空图像直接返回 NONE
  if (image.empty()) {
    return "NONE";
  }

  // 步骤 1：转 HSV 并拆成 H/S/V 三通道（ch[0]=H, ch[1]=S, ch[2]=V）
  const cv::Mat hsv = preprocess(image);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);

  // 步骤 2：找出「点亮」像素（饱和度高 S>80 且 亮度高 V>120）
  cv::Mat lit_s;
  cv::Mat lit_v;
  cv::inRange(ch[1], 80, 255, lit_s);
  cv::inRange(ch[2], 120, 255, lit_v);
  cv::Mat lit;
  cv::bitwise_and(lit_s, lit_v, lit);

  // 步骤 3：红色像素（色相是环形的，红色跨 0 两端：0~12 和 168~179）
  cv::Mat red1;
  cv::Mat red2;
  cv::inRange(ch[0], 0, 12, red1);
  cv::inRange(ch[0], 168, 179, red2);
  cv::Mat red;
  cv::bitwise_or(red1, red2, red);
  cv::bitwise_and(red, lit, red);  // 只统计点亮的

  // 步骤 4：黄色像素（H 12~52）
  cv::Mat yellow;
  cv::inRange(ch[0], 12, 52, yellow);
  cv::bitwise_and(yellow, lit, yellow);

  // 步骤 5：绿色像素（H 52~100）
  cv::Mat green;
  cv::inRange(ch[0], 52, 100, green);
  cv::bitwise_and(green, lit, green);

  // 步骤 6：统计三类颜色像素数量
  const int red_n = cv::countNonZero(red);
  const int yellow_n = cv::countNonZero(yellow);
  const int green_n = cv::countNonZero(green);
  const int total = cv::countNonZero(lit);
  if (total == 0) {
    return "NONE";  // 没有点亮的像素
  }

  // 步骤 7：取像素最多的颜色作为结果
  if (red_n >= yellow_n && red_n >= green_n) {
    return "RED";
  }
  if (yellow_n >= red_n && yellow_n >= green_n) {
    return "YELLOW";
  }
  return "GREEN";
}
