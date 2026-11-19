/**
 * @file    digit_recognizer.cpp
 * @brief   8x8 点阵数字识别（找板子 + 切格子 + 模板匹配）
 * @version 0.5.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 思路（大白话，四步）：
 *   1. 找「红色的板子」（画面里红色、颜色浓的区域里最大的那块）
 *   2. 把板子切成 8x8 个格子
 *   3. 每格中心红不红：红=亮=1，不红=灭=0，得到 8x8 图案
 *   4. 拿图案和数字模板比（差异最小的那个就是答案）
 */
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

/**
 * @brief 把 8x8 图案和模板比对，返回最像的数字。
 */
std::string DigitRecognizer::matchDigit(const std::vector<std::string> &pattern) {
  // 模板库：数字 -> 8 行 8 列的 0/1 图案（1=亮）
  static const std::vector<std::pair<std::string, std::vector<std::string>>>
      kTemplates = {
          {"1", {"00011000", "00111000", "00011000", "00011000",
                 "00011000", "00011000", "00011000", "01111110"}},
          {"2", {"00111100", "01100110", "00001110", "00111100",
                 "00011100", "11111100", "11111110", "00111110"}},
          {"3", {"00111100", "01100110", "00000110", "00111100",
                 "00000110", "00000110", "01100110", "00111100"}},
      };

  std::string best = "?";
  int bestDiff = 999;
  for (const auto &t : kTemplates) {
    int diff = 0;
    for (int r = 0; r < 8 && r < static_cast<int>(t.second.size()); ++r) {
      for (int c = 0; c < 8 && c < static_cast<int>(pattern[r].size()); ++c) {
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
  // 差异太大（>20 格）视为没匹配上
  if (bestDiff <= 20) {
    return best;
  }
  return "?";
}

std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image) {
  std::vector<std::string> results;
  if (image.empty()) {
    return results;
  }

  // ===== 第 1 步：找红色的板子 =====
  cv::Mat hsv;
  cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);
  cv::Mat red1;
  cv::Mat red2;
  cv::inRange(ch[0], 0, 15, red1);
  cv::inRange(ch[0], 165, 179, red2);
  cv::Mat red;
  cv::bitwise_or(red1, red2, red);
  cv::Mat colorful;
  cv::inRange(ch[1], 60, 255, colorful);
  cv::bitwise_and(red, colorful, red);

  std::vector<std::vector<cv::Point>> blobs;
  cv::findContours(red, blobs, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  if (blobs.empty()) {
    std::cout << "[Digit] 没找到红色板子" << std::endl;
    return results;
  }
  int bigIdx = 0;
  double bigArea = 0.0;
  for (size_t i = 0; i < blobs.size(); ++i) {
    const double a = cv::contourArea(blobs[i]);
    if (a > bigArea) {
      bigArea = a;
      bigIdx = static_cast<int>(i);
    }
  }
  const cv::Rect board = cv::boundingRect(blobs[bigIdx]);

  // ===== 第 2 步 + 第 3 步：切成 8x8，每格看红不红 =====
  std::vector<std::string> pattern;
  for (int r = 0; r < 8; ++r) {
    std::string line;
    for (int c = 0; c < 8; ++c) {
      const int cx = board.x + (c * 2 + 1) * board.width / 16;
      const int cy = board.y + (r * 2 + 1) * board.height / 16;
      if (cy < 0 || cy >= image.rows || cx < 0 || cx >= image.cols) {
        line += "0";
        continue;
      }
      const cv::Vec3b bgr = image.at<cv::Vec3b>(cy, cx);
      const bool lit = (bgr[2] > 120 && bgr[2] > static_cast<int>(bgr[1]) + 40);
      line += lit ? "1" : "0";
    }
    pattern.push_back(line);
    std::cout << "  " << line << std::endl;
  }

  // ===== 第 4 步：和模板比对 =====
  const std::string digit = matchDigit(pattern);
  if (digit != "?") {
    results.push_back(digit);
  }
  return results;
}
