/// @file line_optimizer_scene.hpp
/// @brief The ridge and the start lines on which the line optimizer is measured, for every version of it.
///
/// The image is a Gaussian ridge of 1 px along a known segment, 200 x 200 px, as a gradient magnitude along an
/// edge looks. Each start is the segment shifted across by up to 0.8 px and turned by up to 0.8 degrees. The
/// error of a result is the mean distance of its two end points to the true line.

#pragma once

#include <geometry/line.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <numbers>
#include <vector>

constexpr double kDegree = std::numbers::pi / 180;

inline lsfm::LineSegment<double> ridge_line() {
  return {lsfm::Vec2<double>(40.0, 60.0), lsfm::Vec2<double>(160.0, 110.0)};
}

inline cv::Mat ridge(const lsfm::LineSegment<double>& line) {
  cv::Mat img(200, 200, CV_32F);
  for (int y = 0; y < img.rows; ++y) {
    for (int x = 0; x < img.cols; ++x) {
      const double d = line.distance(static_cast<double>(x), static_cast<double>(y));
      img.at<float>(y, x) = static_cast<float>(100 * std::exp(-d * d / 2));
    }
  }
  return img;
}

inline std::vector<lsfm::LineSegment<double>> ridge_starts(const lsfm::LineSegment<double>& truth, int count) {
  std::vector<lsfm::LineSegment<double>> starts;
  cv::RNG rng(1);
  for (int i = 0; i != count; ++i) {
    lsfm::LineSegment<double> s = truth;
    s.translateOrtho(rng.uniform(-0.8, 0.8));
    s.rotate(rng.uniform(-0.8, 0.8) * kDegree, s.center());
    starts.push_back(s);
  }
  return starts;
}

inline double mean_error(const lsfm::LineSegment<double>& truth, const std::vector<lsfm::LineSegment<double>>& lines) {
  double error = 0;
  for (const auto& line : lines)
    error += (std::abs(truth.distance(line.startPoint())) + std::abs(truth.distance(line.endPoint()))) / 2;
  return error / static_cast<double>(lines.size());
}
