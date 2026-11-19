/**
 * @file    main.cpp
 * @brief   视觉识别入口：图片模式 / 摄像头模式，可选串口发送
 * @version 1.3.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 用法：
 *   ./rm_vision <图片路径> [串口设备]   # 图片模式
 *   ./rm_vision camera [串口设备]       # 摄像头实时模式
 */
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "digit_recognizer.h"
#include "light_board_recognizer.h"
#include "serial_sender.h"

// 摄像头实时模式：循环读帧，识别 颜色 + 数字（只在结果变化时打印）
static void runCamera(SerialSender *serial) {
  cv::VideoCapture cap(0);
  if (!cap.isOpened()) {
    std::cerr << "无法打开摄像头（/dev/video0），请用 usbipd 透传摄像头" << std::endl;
    return;
  }
  std::cout << "摄像头已打开，按 Ctrl+C 退出" << std::endl;
  LightBoardRecognizer light;
  DigitRecognizer digit;
  std::string last_msg;  // 上一帧的结果，用来避免刷屏
  while (true) {
    cv::Mat frame;
    cap >> frame;
    if (frame.empty()) {
      break;
    }
    const std::string color = light.recognizeColor(frame);
    const std::vector<std::string> digits = digit.recognize(frame, false);
    const std::string digit_str = digits.empty() ? "?" : digits[0];
    const std::string msg = "颜色: " + color + "  数字: " + digit_str;
    if (msg != last_msg) {  // 只有结果变了才打印
      std::cout << msg << std::endl;
      last_msg = msg;
    }
    if (serial != nullptr) {
      serial->sendColor(color);
      for (const auto &d : digits) {
        serial->sendDigit(d);
      }
    }
  }
}

int main(int argc, char **argv) {
  if (argc < 2) {
    std::cout << "用法:" << std::endl;
    std::cout << "  " << argv[0] << " <图片路径> [串口设备]  # 图片模式" << std::endl;
    std::cout << "  " << argv[0] << " camera [串口设备]      # 摄像头模式" << std::endl;
    return 1;
  }

  // 可选：打开串口（对接电控）
  SerialSender serial;
  SerialSender *sp = nullptr;
  if (argc >= 3) {
    if (serial.open(argv[2])) {
      sp = &serial;
    }
  }

  const std::string path = argv[1];
  if (path == "camera") {
    runCamera(sp);
    return 0;
  }

  // 图片模式
  const cv::Mat image = cv::imread(path);
  if (image.empty()) {
    std::cerr << "读取图片失败: " << path << std::endl;
    return 1;
  }

  LightBoardRecognizer light;
  const std::string color = light.recognizeColor(image);
  std::cout << "灯牌颜色: " << color << std::endl;

  DigitRecognizer digit;
  const std::vector<std::string> digits = digit.recognize(image, true);
  std::cout << "数字识别: ";
  if (digits.empty()) {
    std::cout << "(没认出来)";
  } else {
    for (const auto &d : digits) {
      std::cout << d;
    }
  }
  std::cout << std::endl;

  if (sp != nullptr) {
    sp->sendColor(color);
    for (const auto &d : digits) {
      sp->sendDigit(d);
    }
    std::cout << "已通过串口发送: " << argv[2] << std::endl;
  }
  return 0;
}
