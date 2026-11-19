/**
 * @file    digit_recognizer.h
 * @brief   8x8 LED 点阵数字识别（网格检测 + 图案打印）
 * @version 0.2.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 说明：摄像头随车移动，需每帧实时处理。
 *   当前：霍夫圆检测 8x8 网格 + 打印 0/1 图案
 *   待完善：图案 -> 数字 的模板匹配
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
   * @param image 输入图像。
   * @return 灰度图像。
   */
  cv::Mat preprocess(const cv::Mat &image);
};

#endif  // DIGIT_RECOGNIZER_H_
