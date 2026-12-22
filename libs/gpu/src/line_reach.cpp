//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "line_reach.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace lsfm {
namespace detail {

namespace {

constexpr double kReachLimit = 16777216.0;  // 2^24

}  // namespace

void check_line_reach(const std::string& descriptor, const LineSegment2f& line, std::size_t index, double margin) {
  const float values[] = {line.normalX(), line.normalY(), line.originDist(), line.start(), line.end()};
  if (!std::all_of(std::begin(values), std::end(values), [](float value) { return std::isfinite(value); })) {
    throw std::invalid_argument(descriptor + " got line " + std::to_string(index) + " that is not finite");
  }
  // A normal longer than one stretches the steps along the region by as much.
  const double scale =
      std::max({1.0, std::abs(static_cast<double>(line.normalX())), std::abs(static_cast<double>(line.normalY()))});
  const double length = std::abs(static_cast<double>(line.end()) - static_cast<double>(line.start()));
  const double extent = scale * (length / 2.0 + margin);
  const Vec2f center = line.centerPoint();
  const double reach_x = std::abs(static_cast<double>(getX(center))) + extent;
  const double reach_y = std::abs(static_cast<double>(getY(center))) + extent;
  // Not `reach > limit`, which is false for a value that is not a number.
  if (!(reach_x <= kReachLimit && reach_y <= kReachLimit)) {
    throw std::invalid_argument(descriptor + " got line " + std::to_string(index) +
                                " whose region reaches beyond 2^24 pixels from the origin");
  }
}

}  // namespace detail
}  // namespace lsfm
