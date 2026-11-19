/**
 * @file    light_board_recognizer.cpp
 * @brief   灯牌颜色识别（红 / 黄 / 绿）
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 */
#include "light_board_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

LightBoardRecognizer::LightBoardRecognizer() {}

LightBoardRecognizer::~LightBoardRecognizer() {}

cv::Mat LightBoardRecognizer::preprocess(const cv::Mat &image) {
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  return hsv;
}

std::string LightBoardRecognizer::recognizeColor(const cv::Mat &image) {
  if (image.empty()) {
    return "NONE";
  }
  const cv::Mat hsv = preprocess(image);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);

  // 点亮像素：饱和度 > 80 且 亮度 > 120
  cv::Mat lit_s;
  cv::Mat lit_v;
  cv::inRange(ch[1], 80, 255, lit_s);
  cv::inRange(ch[2], 120, 255, lit_v);
  cv::Mat lit;
  cv::bitwise_and(lit_s, lit_v, lit);

  // 红：H <= 12 或 H >= 168
  cv::Mat red1;
  cv::Mat red2;
  cv::inRange(ch[0], 0, 12, red1);
  cv::inRange(ch[0], 168, 179, red2);
  cv::Mat red;
  cv::bitwise_or(red1, red2, red);
  cv::bitwise_and(red, lit, red);

  // 黄：12 < H <= 52
  cv::Mat yellow;
  cv::inRange(ch[0], 12, 52, yellow);
  cv::bitwise_and(yellow, lit, yellow);

  // 绿：52 < H <= 100
  cv::Mat green;
  cv::inRange(ch[0], 52, 100, green);
  cv::bitwise_and(green, lit, green);

  const int red_n = cv::countNonZero(red);
  const int yellow_n = cv::countNonZero(yellow);
  const int green_n = cv::countNonZero(green);
  const int total = cv::countNonZero(lit);
  if (total == 0) {
    return "NONE";
  }
  if (red_n >= yellow_n && red_n >= green_n) {
    return "RED";
  }
  if (yellow_n >= red_n && yellow_n >= green_n) {
    return "YELLOW";
  }
  return "GREEN";
}
