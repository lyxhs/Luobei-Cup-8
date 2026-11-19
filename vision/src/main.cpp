/**
 * @file    main.cpp
 * @brief   视觉识别入口
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 */
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "digit_recognizer.h"
#include "light_board_recognizer.h"

int main(int argc, char **argv) {
  if (argc < 2) {
    std::cout << "用法: " << argv[0] << " <图片路径>" << std::endl;
    return 1;
  }
  const std::string path = argv[1];
  const cv::Mat image = cv::imread(path);
  if (image.empty()) {
    std::cerr << "读取图片失败: " << path << std::endl;
    return 1;
  }
  LightBoardRecognizer light;
  const std::string color = light.recognizeColor(image);
  std::cout << "灯牌颜色: " << color << std::endl;
  DigitRecognizer digit;
  const std::vector<std::string> digits = digit.recognize(image);
  std::cout << "数字识别: " << digits.size() << " 个" << std::endl;
  return 0;
}
