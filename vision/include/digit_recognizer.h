// digit_recognizer.h - 8x8 点阵数字识别
// zephyr3185ovo  2026-11-25  v0.9.0
#ifndef DIGIT_RECOGNIZER_H_
#define DIGIT_RECOGNIZER_H_

#include <string>
#include <vector>

#include <opencv2/core.hpp>

class DigitRecognizer {
 public:
  DigitRecognizer();
  ~DigitRecognizer();

  // 识别 8x8 点阵上的数字；verbose=true 会打印 8x8 图案
  std::vector<std::string> recognize(const cv::Mat &image, bool verbose = false);

 private:
  cv::Mat preprocess(const cv::Mat &image);
  std::vector<cv::Point2f> detectDots(const cv::Mat &image);
  std::string matchDigit(const std::vector<std::string> &pattern);
};

#endif  // DIGIT_RECOGNIZER_H_
