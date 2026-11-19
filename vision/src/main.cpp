/**
 * @file    main.cpp
 * @brief   视觉识别入口：识别颜色/数字，可选串口发给电控
 * @version 1.0.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 用法：./rm_vision <图片路径> [串口设备]
 *   例：./rm_vision test.png /dev/ttyUSB0
 */
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "digit_recognizer.h"
#include "light_board_recognizer.h"
#include "serial_sender.h"

int main(int argc, char **argv) {
  if (argc < 2) {
    std::cout << "用法: " << argv[0] << " <图片路径> [串口设备]" << std::endl;
    return 1;
  }
  const std::string path = argv[1];
  const cv::Mat image = cv::imread(path);
  if (image.empty()) {
    std::cerr << "读取图片失败: " << path << std::endl;
    return 1;
  }

  // 1. 灯牌颜色识别
  LightBoardRecognizer light;
  const std::string color = light.recognizeColor(image);
  std::cout << "灯牌颜色: " << color << std::endl;

  // 2. 数字识别（开发中）
  DigitRecognizer digit;
  const std::vector<std::string> digits = digit.recognize(image);
  std::cout << "数字识别: " << digits.size() << " 个" << std::endl;

  // 3. 可选：传了串口设备就把结果发出去（对接电控）
  if (argc >= 3) {
    SerialSender serial;
    if (serial.open(argv[2])) {
      serial.sendColor(color);
      for (const auto &d : digits) {
        serial.sendDigit(d);
      }
      std::cout << "已通过串口发送: " << argv[2] << std::endl;
    }
  }
  return 0;
}
