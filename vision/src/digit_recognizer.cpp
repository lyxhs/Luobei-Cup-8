/**
 * @file    digit_recognizer.cpp
 * @brief   8x8 点阵数字识别（用最简单的方法，不用霍夫圆）
 * @version 0.3.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 思路（大白话，三步）：
 *   1. 找「红色的板子」：灯牌板是红的，把画面里红色、颜色很浓的区域找出来，最大的那块就是板子
 *   2. 把板子切成 8x8 个格子
 *   3. 看每个格子的中心红不红：红 = 亮 = 1，不红 = 灭 = 0
 *   得到 0/1 图案后，就能和数字模板比对（下一步做）
 */
#include "digit_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

DigitRecognizer::DigitRecognizer() {}

DigitRecognizer::~DigitRecognizer() {}

/**
 * @brief 预处理：彩图转灰度。
 * @param image 输入图像。
 * @return 灰度图像。
 */
cv::Mat DigitRecognizer::preprocess(const cv::Mat &image) {
  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = image.clone();
  }
  return gray;
}

/**
 * @brief 识别数字（当前输出 8x8 图案，模板匹配待完善）。
 * @param image 输入 BGR 图像。
 * @return 识别到的数字字符串列表。
 */
std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image) {
  std::vector<std::string> results;
  if (image.empty()) {
    return results;
  }

  // ===== 第 1 步：找红色的板子 =====
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);  // ch[0]=色相 ch[1]=饱和度 ch[2]=亮度

  // 红色在色相上分两段（0~15 和 165~179）
  cv::Mat red1;
  cv::Mat red2;
  cv::inRange(ch[0], 0, 15, red1);
  cv::inRange(ch[0], 165, 179, red2);
  cv::Mat red;
  cv::bitwise_or(red1, red2, red);

  // 只要「颜色浓」的（排除白色背景）
  cv::Mat colorful;
  cv::inRange(ch[1], 60, 255, colorful);
  cv::bitwise_and(red, colorful, red);

  // 从红色区域里挑出最大的一块，就是板子
  std::vector<std::vector<cv::Point>> blobs;
  cv::findContours(red, blobs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (blobs.empty()) {
    std::cout << "[Digit] 没找到红色板子" << std::endl;
    return results;
  }
  int bigIdx = 0;
  double bigArea = 0.0;
  for (size_t i = 0; i < blobs.size(); ++i) {
    const double a = cv::contourArea(blobs[i]);
    if (a > bigArea) {
      bigArea = a;
      bigIdx = static_cast<int>(i);
    }
  }
  const cv::Rect board = cv::boundingRect(blobs[bigIdx]);
  std::cout << "[Digit] 找到板子: x=" << board.x << " y=" << board.y
            << " 宽=" << board.width << " 高=" << board.height << std::endl;

  // ===== 第 2 步：把板子切成 8x8 格，每格看红不红 =====
  for (int r = 0; r < 8; ++r) {
    std::string line;
    for (int c = 0; c < 8; ++c) {
      // 算出这一格的中心点
      const int cx = board.x + (c * 2 + 1) * board.width / 16;
      const int cy = board.y + (r * 2 + 1) * board.height / 16;
      // 看中心点红不红：红通道高，且明显比绿通道高
      const cv::Vec3b bgr = image.at<cv::Vec3b>(cy, cx);
      const bool lit = (bgr[2] > 120 && bgr[2] > static_cast<int>(bgr[1]) + 40);
      line += lit ? "1" : "0";
    }
    std::cout << "  " << line << std::endl;
  }

  // ===== 第 3 步：图案和数字模板比对（待完善）=====
  results = {"?"};
  return results;
}
