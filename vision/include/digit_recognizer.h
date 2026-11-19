/**
 * @file    digit_recognizer.h
 * @brief   8x8 LED 点阵数字识别（开发中）
 * @version 0.1.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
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
  cv::Mat preprocess(const cv::Mat &image);
};

#endif  // DIGIT_RECOGNIZER_H_
