// light_board_recognizer.h - 灯牌颜色识别（红/黄/绿）
// zephyr3185ovo  2026-11-19  v1.0.0
#ifndef LIGHT_BOARD_RECOGNIZER_H_
#define LIGHT_BOARD_RECOGNIZER_H_

#include <string>
#include <vector>

#include <opencv2/core.hpp>

class LightBoardRecognizer {
 public:
  LightBoardRecognizer();
  ~LightBoardRecognizer();

  // 返回 "RED" / "YELLOW" / "GREEN" / "NONE"
  std::string recognizeColor(const cv::Mat &image);

 private:
  cv::Mat preprocess(const cv::Mat &image);
};

#endif  // LIGHT_BOARD_RECOGNIZER_H_
