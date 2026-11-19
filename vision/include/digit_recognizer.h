/**
 * @file    digit_recognizer.h
 * @brief   8x8 点阵数字识别（简单方法 + 模板匹配）
 * @version 0.4.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 思路（大白话）：
 *   1. 找红色板子 -> 切成 8x8 -> 每格看红不红，得到 0/1 图案
 *   2. 拿图案和「数字模板」比，最像的那个就是数字
 */
#ifndef DIGIT_RECOGNIZER_H_
#define DIGIT_RECOGNIZER_H_

#include <string>
#include <vector>

#include <opencv2/core.hpp>

class DigitRecognizer {
 public:
  DigitRecognizer();
  ~DigitRecognizer();

  /**
   * @brief 识别单张图中的数字。
   * @param image 输入图像（BGR）。
   * @return 识别到的数字字符串列表（如 {"2"}）。
   */
  std::vector<std::string> recognize(const cv::Mat &image);

 private:
  /**
   * @brief 预处理：彩图转灰度。
   */
  cv::Mat preprocess(const cv::Mat &image);

  /**
   * @brief 把 8x8 的 0/1 图案和数字模板比对。
   * @param pattern 8 行字符串，每行 8 个 '0'/'1'。
   * @return 匹配到的数字，匹配不上返回 "?"。
   */
  std::string matchDigit(const std::vector<std::string> &pattern);
};

#endif  // DIGIT_RECOGNIZER_H_
