/**
 * @file    digit_recognizer.cpp
 * @brief   8x8 LED 点阵数字识别（网格检测 + 图案打印）
 * @version 0.2.0
 * @date    2026-11-19
 * @author  zephyr3185ovo
 *
 * 原理（面向随车移动的摄像头，每帧实时处理）：
 *   1. 霍夫圆检测找到每个 LED 灯珠
 *   2. 按 y 聚类成行，得到 8x8 网格
 *   3. 每格读取「点亮/熄灭」，打印成 0/1 图案
 *   4. 图案与数字模板匹配（待完善）
 */
#include "digit_recognizer.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <opencv2/imgproc.hpp>

DigitRecognizer::DigitRecognizer() {}

DigitRecognizer::~DigitRecognizer() {}

/**
 * @brief 预处理：彩图转灰度。
 * @param image 输入图像（BGR 或灰度）。
 * @return 灰度图像。
 */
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
 * @brief 识别数字（当前输出 8x8 图案，模板匹配待完善）。
 * @param image 输入 BGR 图像。
 * @return 识别到的数字字符串列表。
 */
std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image) {
  std::vector<std::string> results;
  if (image.empty()) {
    return results;
  }
  const cv::Mat gray = preprocess(image);

  // 步骤 1：中值滤波去噪，霍夫圆检测 LED 灯珠
  cv::Mat blurred;
  cv::medianBlur(gray, blurred, 5);
  std::vector<cv::Vec3f> circles;
  cv::HoughCircles(blurred, circles, cv::HOUGH_GRADIENT, 1.2, 25, 100, 30, 9, 30);

  // 灯珠太少，判断失败
  if (circles.size() < 40) {
    std::cout << "[Digit] 灯珠太少(" << circles.size() << ")，跳过" << std::endl;
    return results;
  }

  // 步骤 2：按 y 坐标排序并聚类成行
  std::vector<cv::Point2f> pts;
  for (const auto &c : circles) {
    pts.push_back(cv::Point2f(c[0], c[1]));
  }
  std::sort(pts.begin(), pts.end(),
            [](const cv::Point2f &a, const cv::Point2f &b) { return a.y < b.y; });

  std::vector<std::vector<cv::Point2f>> rows;
  for (const auto &p : pts) {
    if (rows.empty() || std::abs(p.y - rows.back().front().y) > 15.0) {
      rows.push_back({p});
    } else {
      rows.back().push_back(p);
    }
  }
  std::cout << "[Digit] 检测到 " << rows.size() << " 行" << std::endl;

  // 步骤 3：每行按 x 排序，读每格亮灭（亮红 = 点亮）
  for (auto &row : rows) {
    std::sort(row.begin(), row.end(),
              [](const cv::Point2f &a, const cv::Point2f &b) { return a.x < b.x; });
    std::string line;
    for (const auto &p : row) {
      const int x = std::min(std::max(static_cast<int>(p.x), 0), image.cols - 1);
      const int y = std::min(std::max(static_cast<int>(p.y), 0), image.rows - 1);
      const cv::Vec3b bgr = image.at<cv::Vec3b>(y, x);
      // 点亮：红色通道高，且明显大于绿通道
      const bool lit = (bgr[2] > 120 && bgr[2] > static_cast<int>(bgr[1]) + 40);
      line += lit ? "1" : "0";
    }
    std::cout << "  " << line << std::endl;
  }

  // 步骤 4：模板匹配（待完善）
  results = {"?"};
  return results;
}
