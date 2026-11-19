/**
 * @file    digit_recognizer.cpp
 * @brief   8x8 LED 点阵数字识别（开发中）
 * @version 0.1.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 目标：从 8x8 点阵图识别数字（当前样本为数字 2）。
 * 摄像头随车移动，需每帧透视矫正 + 网格采样。
 */
#include "digit_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

DigitRecognizer::DigitRecognizer() {}

DigitRecognizer::~DigitRecognizer() {}

cv::Mat DigitRecognizer::preprocess(const cv::Mat &image) {
  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = image.clone();
  }
  return gray;
}

std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image) {
  std::vector<std::string> results;
  if (image.empty()) {
    return results;
  }
  const cv::Mat gray = preprocess(image);
  (void)gray;
  // TODO: 1) 找 8x8 网格  2) 读每格亮灭  3) 模板匹配 -> 数字
  return results;
}
