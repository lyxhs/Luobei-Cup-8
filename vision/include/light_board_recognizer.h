/**
 * @file    light_board_recognizer.h
 * @brief   灯牌颜色识别（红 / 黄 / 绿）
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 */
#ifndef LIGHT_BOARD_RECOGNIZER_H_
#define LIGHT_BOARD_RECOGNIZER_H_

#include <string>
#include <vector>

#include <opencv2/core.hpp>

class LightBoardRecognizer {
 public:
  LightBoardRecognizer();
  ~LightBoardRecognizer();

  /**
   * @brief 识别灯牌颜色。
   * @param image 输入图像（BGR）。
   * @return "RED" / "YELLOW" / "GREEN" / "NONE"
   */
  std::string recognizeColor(const cv::Mat &image);

 private:
  cv::Mat preprocess(const cv::Mat &image);
};

#endif  // LIGHT_BOARD_RECOGNIZER_H_
