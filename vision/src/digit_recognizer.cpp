/**
 * @file    digit_recognizer.cpp
 * @brief   8x8 LED 点阵数字识别（开发中）
 * @version 0.1.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 目标：从 8x8 点阵图识别数字（当前样本为数字 2）。
 * 摄像头随车移动，需每帧做：找网格 -> 读亮灭 -> 模板匹配。
 */
#include "digit_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

// 构造函数
DigitRecognizer::DigitRecognizer() {}

// 析构函数
DigitRecognizer::~DigitRecognizer() {}

/**
 * @brief 预处理：彩图转灰度。
 * @param image 输入图像（BGR 或灰度）。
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
 * @brief 识别数字（当前为空实现，待完善）。
 * @param image 输入 BGR 图像。
 * @return 识别到的数字字符串列表。
 */
std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image) {
  std::vector<std::string> results;
  if (image.empty()) {
    return results;
  }
  const cv::Mat gray = preprocess(image);
  (void)gray;
  // TODO 步骤 1：找 8x8 点阵网格（透视矫正）
  // TODO 步骤 2：读每格亮灭，组成 8x8 的 0/1 图案
  // TODO 步骤 3：和数字模板匹配，得到数字
  return results;
}
