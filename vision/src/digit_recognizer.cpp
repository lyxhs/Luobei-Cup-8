// digit_recognizer.cpp - 8x8 点阵数字识别
// zephyr3185ovo  2026-11-25  v0.9.0
//
// 流程：
//   1. 找亮点（亮灯珠）——两套判据自动切换，适配白点/红点
//   2. 按位置把亮点聚成「列」和「行」
//   3. 读成 0/1 图案
//   4. 和数字模板比，最像的那个就是数字

#include "digit_recognizer.h"

#include <algorithm>
#include <cmath>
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

namespace {

// 找亮点：use_sat=true 用「低饱和+亮」（白/黄点）；false 用「很亮」（红点）
std::vector<cv::Point2f> findDots(const cv::Mat &img, bool use_sat) {
  cv::Mat hsv;
  cv::cvtColor(img, hsv, cv::COLOR_BGR2HSV);
  std::vector<cv::Mat> ch;
  cv::split(hsv, ch);  // ch[0]=H ch[1]=S ch[2]=V
  cv::Mat mask;
  if (use_sat) {
    cv::Mat m1;
    cv::Mat m2;
    cv::inRange(ch[1], 0, 180, m1);    // S < 180
    cv::inRange(ch[2], 150, 255, m2);  // V > 150
    cv::bitwise_and(m1, m2, mask);
  } else {
    cv::inRange(ch[2], 230, 255, mask);  // V > 230
  }
  cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat::ones(3, 3, CV_8U));

  std::vector<std::vector<cv::Point>> cnts;
  cv::findContours(mask, cnts, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  std::vector<cv::Point2f> dots;
  for (const auto &c : cnts) {
    double a = cv::contourArea(c);
    if (a < 100 || a > 3000) continue;  // 去掉噪点和大色块
    cv::Moments m = cv::moments(c);
    if (m.m00 == 0) continue;
    dots.push_back(cv::Point2f(static_cast<float>(m.m10 / m.m00),
                               static_cast<float>(m.m01 / m.m00)));
  }
  return dots;
}

// 把一组坐标按间隔聚成簇，返回每簇中心
std::vector<float> cluster(const std::vector<float> &vals, float gap) {
  std::vector<float> sorted = vals;
  std::sort(sorted.begin(), sorted.end());
  std::vector<std::vector<float>> groups;
  for (float v : sorted) {
    if (groups.empty() || v - groups.back().back() > gap) {
      groups.push_back({v});
    } else {
      groups.back().push_back(v);
    }
  }
  std::vector<float> centers;
  for (const auto &g : groups) {
    float sum = 0;
    for (float x : g) sum += x;
    centers.push_back(sum / static_cast<float>(g.size()));
  }
  return centers;
}

// 找离 v 最近的簇下标
int nearest(const std::vector<float> &centers, float v) {
  int best = 0;
  float bd = 1e9f;
  for (std::size_t i = 0; i < centers.size(); ++i) {
    float d = std::abs(centers[i] - v);
    if (d < bd) {
      bd = d;
      best = static_cast<int>(i);
    }
  }
  return best;
}

}  // namespace

// 找亮点 + 聚成行/列 + 读成 8x8 图案
std::vector<cv::Point2f> DigitRecognizer::detectDots(const cv::Mat &image) {
  std::vector<cv::Point2f> dots = findDots(image, true);
  if (dots.size() < 5 || dots.size() > 45) {  // 白点检测失败，改用红点
    dots = findDots(image, false);
  }
  return dots;
}

// 和模板比，差异最少的那个就是结果
std::string DigitRecognizer::matchDigit(const std::vector<std::string> &pattern) {
  static const std::vector<std::pair<std::string, std::vector<std::string>>> kTemplates = {
      {"1", {"00110000", "01110000", "00110000", "00110000",
             "00110000", "00110000", "11111100", "00000000"}},
      {"2", {"01111000", "11001100", "00001100", "00011110",
             "00111000", "01100000", "11111100", "00000000"}},
      {"3", {"01111000", "11001100", "00001100", "00111000",
             "11001100", "01111000", "00000000", "00000000"}},
  };
  std::string best = "?";
  int bestDiff = 999;
  for (const auto &t : kTemplates) {
    int diff = 0;
    for (int r = 0; r < 8; ++r) {
      for (int c = 0; c < 8; ++c) {
        if (pattern[r][c] != t.second[r][c]) ++diff;
      }
    }
    if (diff < bestDiff) {
      bestDiff = diff;
      best = t.first;
    }
  }
  return bestDiff <= 30 ? best : "?";
}

std::vector<std::string> DigitRecognizer::recognize(const cv::Mat &image,
                                                    bool verbose) {
  std::vector<std::string> results;
  if (image.empty()) return results;

  const std::vector<cv::Point2f> dots = detectDots(image);
  if (dots.size() < 5) {
    if (verbose) std::cout << "[Digit] 亮点太少(" << dots.size() << ")" << std::endl;
    return results;
  }

  std::vector<float> xs;
  std::vector<float> ys;
  for (const auto &p : dots) {
    xs.push_back(p.x);
    ys.push_back(p.y);
  }
  const std::vector<float> cols = cluster(xs, 40.0f);
  const std::vector<float> rows = cluster(ys, 40.0f);

  std::vector<std::string> grid(rows.size(), std::string(cols.size(), '0'));
  for (const auto &p : dots) {
    int ci = nearest(cols, p.x);
    int ri = nearest(rows, p.y);
    if (std::abs(cols[ci] - p.x) < 45.0f && std::abs(rows[ri] - p.y) < 45.0f) {
      grid[ri][ci] = '1';
    }
  }

  // 补齐成 8x8（右下补 0）
  for (auto &line : grid) {
    if (line.size() < 8) line += std::string(8 - line.size(), '0');
    else line = line.substr(0, 8);
  }
  while (grid.size() < 8) grid.push_back("00000000");
  grid.resize(8);

  if (verbose) {
    std::cout << "[Digit] " << dots.size() << " 个亮点, "
              << cols.size() << " 列 x " << rows.size() << " 行" << std::endl;
    for (const auto &l : grid) std::cout << "  " << l << std::endl;
  }

  const std::string digit = matchDigit(grid);
  if (digit != "?") results.push_back(digit);
  return results;
}
