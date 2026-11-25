// light_board_recognizer.cpp - 灯牌颜色识别（红/黄/绿）
// zephyr3185ovo  2026-11-19  v1.0.0

#include "light_board_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

LightBoardRecognizer::LightBoardRecognizer() {}

LightBoardRecognizer::~LightBoardRecognizer() {}

// BGR 转 HSV
cv::Mat LightBoardRecognizer::preprocess(const cv::Mat &image) {
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  return hsv;
}

// 统计点亮像素里红/黄/绿的占比，取最多的
std::string LightBoardRecognizer::recognizeColor(const cv::Mat &image) {
  if (image.empty()) {
    return "NONE";
  }

  cv::Mat hsv = preprocess(image);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);  // ch[0]=H, ch[1]=S, ch[2]=V

  // 点亮像素：S>80 且 V>120
  cv::Mat lit_s;
  cv::Mat lit_v;
  cv::Mat lit;
  cv::inRange(ch[1], 80, 255, lit_s);
  cv::inRange(ch[2], 120, 255, lit_v);
  cv::bitwise_and(lit_s, lit_v, lit);

  // 红色：H 跨 0 两端（0~12 和 168~179）
  cv::Mat r1;
  cv::Mat r2;
  cv::Mat red;
  cv::inRange(ch[0], 0, 12, r1);
  cv::inRange(ch[0], 168, 179, r2);
  cv::bitwise_or(r1, r2, red);
  cv::bitwise_and(red, lit, red);

  // 黄色：H 12~52
  cv::Mat yellow;
  cv::inRange(ch[0], 12, 52, yellow);
  cv::bitwise_and(yellow, lit, yellow);

  // 绿色：H 52~100
  cv::Mat green;
  cv::inRange(ch[0], 52, 100, green);
  cv::bitwise_and(green, lit, green);

  int rn = cv::countNonZero(red);
  int yn = cv::countNonZero(yellow);
  int gn = cv::countNonZero(green);
  if (cv::countNonZero(lit) == 0) {
    return "NONE";
  }
  if (rn >= yn && rn >= gn) {
    return "RED";
  }
  if (yn >= rn && yn >= gn) {
    return "YELLOW";
  }
  return "GREEN";
}
