// main.cpp - 视觉入口：图片 / 摄像头模式，可选串口发送
// zephyr3185ovo  2026-11-19  v1.4.0

#include <iostream>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "digit_recognizer.h"
#include "light_board_recognizer.h"
#include "serial_sender.h"

// 摄像头模式：实时识别颜色+数字，结果变了才打印
static void runCamera(SerialSender &serial, bool send_serial) {
  cv::VideoCapture cap(0);
  if (!cap.isOpened()) {
    std::cerr << "打不开摄像头（/dev/video0），先用 usbipd 透传" << std::endl;
    return;
  }
  std::cout << "摄像头已打开，Ctrl+C 退出" << std::endl;

  LightBoardRecognizer light;
  DigitRecognizer digit;
  std::string last;

  while (true) {
    cv::Mat frame;
    cap >> frame;
    if (frame.empty()) {
      break;
    }

    std::string color = light.recognizeColor(frame);
    std::vector<std::string> digits = digit.recognize(frame, false);
    std::string d = digits.empty() ? "?" : digits[0];

    std::string msg = "颜色: " + color + "  数字: " + d;
    if (msg != last) {
      std::cout << msg << std::endl;
      last = msg;
    }
    if (send_serial) {
      serial.sendColor(color);
      for (const auto &x : digits) {
        serial.sendDigit(x);
      }
    }
  }
}

int main(int argc, char **argv) {
  if (argc < 2) {
    std::cout << "用法: " << argv[0] << " <图片路径> [串口设备]" << std::endl;
    std::cout << "      " << argv[0] << " camera [串口设备]" << std::endl;
    return 1;
  }

  SerialSender serial;
  bool send_serial = false;
  if (argc >= 3) {
    send_serial = serial.open(argv[2]);
  }

  std::string path = argv[1];
  if (path == "camera") {
    runCamera(serial, send_serial);
    return 0;
  }

  cv::Mat image = cv::imread(path);
  if (image.empty()) {
    std::cerr << "读图失败: " << path << std::endl;
    return 1;
  }

  LightBoardRecognizer light;
  std::string color = light.recognizeColor(image);
  std::cout << "颜色: " << color << std::endl;

  DigitRecognizer digit;
  std::vector<std::string> digits = digit.recognize(image, true);
  std::cout << "数字: ";
  if (digits.empty()) {
    std::cout << "?";
  } else {
    for (const auto &d : digits) {
      std::cout << d;
    }
  }
  std::cout << std::endl;

  if (send_serial) {
    serial.sendColor(color);
    for (const auto &d : digits) {
      serial.sendDigit(d);
    }
    std::cout << "已发串口: " << argv[2] << std::endl;
  }
  return 0;
}
