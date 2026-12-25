//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/detail/line_views.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <cstddef>

namespace lsfm {
namespace detail {

namespace {

constexpr int kShift = 8;

}  // namespace

std::vector<LineSegment2f> random_lines(int count, const cv::Size& size, cv::RNG& rng) {
  std::vector<LineSegment2f> lines;
  lines.reserve(static_cast<std::size_t>(count));
  for (int i = 0; i != count; ++i) {
    const float x = rng.uniform(0.0F, static_cast<float>(size.width));
    const float y = rng.uniform(0.0F, static_cast<float>(size.height));
    const float half = rng.uniform(10.0F, 90.0F);
    const float angle = rng.uniform(0.0F, static_cast<float>(2.0 * CV_PI));
    const float dx = half * std::cos(angle);
    const float dy = half * std::sin(angle);
    lines.emplace_back(Vec4f(x - dx, y - dy, x + dx, y + dy));
  }
  return lines;
}

LineViews line_views(int count, const cv::Size& size) {
  cv::RNG rng(42);
  cv::Mat scene(size.height, size.width + kShift, CV_8UC1);
  rng.fill(scene, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(scene, scene, cv::Size(5, 5), 0);
  LineViews views;
  for (int side = 0; side != 2; ++side) {
    LineImages& images = views.images[side];
    images.img = scene(cv::Rect(cv::Point(side * kShift, 0), size)).clone();
    cv::Sobel(images.img, images.gx, CV_16S, 1, 0);
    cv::Sobel(images.img, images.gy, CV_16S, 0, 1);
  }
  const auto shift = static_cast<float>(kShift);
  views.movement = Vec2f(shift, 0.0F);
  views.lines[0] = random_lines(count, size, rng);
  views.lines[1].reserve(views.lines[0].size());
  for (const LineSegment2f& line : views.lines[0]) {
    const Vec2f a = line.startPoint();
    const Vec2f b = line.endPoint();
    views.lines[1].emplace_back(Vec4f(getX(a) - shift, getY(a), getX(b) - shift, getY(b)));
  }
  return views;
}

}  // namespace detail
}  // namespace lsfm
