// digit_recognizer.cpp - 8x8 点阵数字识别
// zephyr3185ovo  2026-11-19  v0.7.0

#include "digit_recognizer.h"

#include <iostream>
#include <opencv2/imgproc.hpp>

DigitRecognizer::DigitRecognizer() {}

DigitRecognizer::~DigitRecognizer() {}

cv::Mat DigitRecognizer::preprocess(const cv::Mat &image) {
  cv::Mat gray;
  if (image.channels() == 3) {
    cv::cvtColor(image, gray, cv::COLOR_BGR2GRAY);
  } else {
    gray = image.clone();
  }
  return gray;
}

// 和模板比，差异最少的那个就是结果
std::string DigitRecognizer::matchDigit(const std::vector<std::string> &pattern) {
  static const std::vector<std::pair<std::string, std::vector<std::string>>> kTemplates = {
      {"1", {"00011000", "00111000", "00011000", "00011000",
             "00011000", "00011000", "01111110", "00000000"}},
      {"2", {"00111100", "01100110", "00000110", "00001100",
             "00011000", "00110000", "00111110", "00000000"}},
      {"3", {"00111100", "01100000", "00000010", "00000110",
             "00011100", "00000110", "00000110", "00111100"}},
  };
  std::string best = "?";
  int bestDiff = 999;
  for (const auto &t : kTemplates) {
    int diff = 0;
    for (int r = 0; r < 8; ++r) {
      for (int c = 0; c < 8; ++c) {
        if (pattern[r][c] != t.second[r][c]) {
          ++diff;
        }
      }
    }
    if (diff < bestDiff) {
      bestDiff = diff;
      best = t.first;
    }
  }
  return bestDiff <= 20 ? best : "?";
}

std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image,
                                                    bool verbose) {
  std::vector<std::string> results;
  if (image.empty()) {
    return results;
  }

  // 找红色板子（红色 + 颜色浓的区域里最大的那块）
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);
  cv::Mat r1;
  cv::Mat r2;
  cv::Mat red;
  cv::inRange(ch[0], 0, 15, r1);
  cv::inRange(ch[0], 165, 179, r2);
  cv::bitwise_or(r1, r2, red);
  cv::Mat sat;
  cv::inRange(ch[1], 60, 255, sat);
  cv::bitwise_and(red, sat, red);

  std::vector<std::vector<cv::Point>> blobs;
  cv::findContours(red, blobs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (blobs.empty()) {
    if (verbose) {
      std::cout << "[Digit] 没找到红色板子" << std::endl;
    }
    return results;
  }
  std::size_t big = 0;
  double area = 0.0;
  for (std::size_t i = 0; i < blobs.size(); ++i) {
    double a = cv::contourArea(blobs[i]);
    if (a > area) {
      area = a;
      big = i;
    }
  }
  cv::Rect board = cv::boundingRect(blobs[big]);

  // 切 8x8，读每格中心红不红
  std::vector<std::string> pattern;
  for (int r = 0; r < 8; ++r) {
    std::string line;
    for (int c = 0; c < 8; ++c) {
      int cx = board.x + (c * 2 + 1) * board.width / 16;
      int cy = board.y + (r * 2 + 1) * board.height / 16;
      if (cy < 0 || cy >= image.rows || cx < 0 || cx >= image.cols) {
        line += "0";
        continue;
      }
      cv::Vec3b bgr = image.at<cv::Vec3b>(cy, cx);
      const bool lit = (bgr[0] > 200) || (bgr[2] > 210 && bgr[1] < 100);
      line += lit ? "1" : "0";
    }
    pattern.push_back(line);
    if (verbose) {
      std::cout << "  " << line << std::endl;
    }
  }

  std::string digit = matchDigit(pattern);
  if (digit != "?") {
    results.push_back(digit);
  }
  return results;
}
