//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "lr_inputs.hpp"

#include "line_reach.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace lsfm {
namespace detail {

namespace {

/// @brief The most positions of a row: one after the other they stay whole numbers of a `float`, and a row's count an
/// `int`.
constexpr double kMaxSteps = 16777216.0;  // 2^24

static_assert(GradImgRows<float>::kValuesPerRow == kLrSumsPerRow);
static_assert(2 * kLrSideRows == kLrRows);

std::string size_text(const cv::Mat& m) { return std::to_string(m.cols) + "x" + std::to_string(m.rows); }

void check_images(const std::string& who, const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& img, bool has_lines) {
  if (!has_lines && gx.empty() && gy.empty() && img.empty()) return;
  const bool integers = gx.type() == CV_16SC1 && gy.type() == CV_16SC1 && img.type() == CV_8UC1;
  const bool floats = gx.type() == CV_32FC1 && gy.type() == CV_32FC1 && img.type() == CV_32FC1;
  if (gx.dims != 2 || gy.dims != 2 || img.dims != 2 || (!integers && !floats)) {
    throw std::invalid_argument(who +
                                " needs three 2-D images: two CV_16SC1 gradients and a CV_8UC1 image, or all CV_32FC1");
  }
  if (gx.size() != gy.size() || gx.size() != img.size()) {
    throw std::invalid_argument(who + " got gradients of " + size_text(gx) + " and " + size_text(gy) +
                                " pixels and an image of " + size_text(img));
  }
  if (has_lines && gx.empty()) throw std::invalid_argument(who + " got lines and empty images");
}

void check_line(const std::string& who, const LineSegment2f& line, const LrSpec& spec, std::size_t index) {
  // The farther row of a side, and the half pixel a line counts longer where it is shorter than one.
  const double margin = std::abs(static_cast<double>(spec.pos)) +
                        std::abs(static_cast<double>(spec.step_dir)) * kLrRowDistance * (kLrSideRows - 1) + 0.5;
  check_line_reach(who, line, index, margin);
  const double length = std::max(1.0, std::floor(static_cast<double>(line.length())));
  if (!(length / static_cast<double>(spec.lstep) <= kMaxSteps)) {
    throw std::invalid_argument(who + " got line " + std::to_string(index) + " with more than 2^24 steps of " +
                                std::to_string(spec.lstep) + " pixels");
  }
}

}  // namespace

GradImgRows<float> lr_rows(const LineSegment2f& line, const LrSpec& spec, bool left) {
  return {line,      kLrSideRows, kLrRowDistance, left ? spec.pos : -spec.pos, left ? spec.step_dir : -spec.step_dir,
          spec.lstep};
}

void check_lr_spec(const std::string& who, const LrSpec& spec) {
  if (!std::isfinite(spec.pos) || !std::isfinite(spec.step_dir)) {
    throw std::invalid_argument(who + " needs a finite pos and step_dir");
  }
  if (!std::isfinite(spec.lstep) || spec.lstep <= 0) {
    throw std::invalid_argument(who + " needs a finite lstep above 0, got " + std::to_string(spec.lstep));
  }
}

void check_lr_inputs(const std::string& who,
                     const cv::Mat& gx,
                     const cv::Mat& gy,
                     const cv::Mat& img,
                     const std::vector<LineSegment2f>& lines,
                     const LrSpec& spec) {
  check_images(who, gx, gy, img, !lines.empty());
  for (std::size_t i = 0; i != lines.size(); ++i) check_line(who, lines[i], spec, i);
}

std::vector<LrRegion> lr_regions(const std::vector<LineSegment2f>& lines, const LrSpec& spec) {
  std::vector<LrRegion> regions;
  regions.reserve(lines.size());
  for (const LineSegment2f& line : lines) {
    LrRegion region;
    int row = 0;
    for (const bool left : {true, false}) {
      const GradImgRows<float> rows = lr_rows(line, spec, left);
      Vec2f first = rows.first();
      for (int i = 0; i != kLrSideRows; ++i, ++row) {
        region.x[row] = getX(first);
        region.y[row] = getY(first);
        first += rows.across();
      }
      region.along_x = getX(rows.along());
      region.along_y = getY(rows.along());
      region.steps = rows.steps();
      region.norm = rows.norm();
    }
    region.normal_x = line.normalX();
    region.normal_y = line.normalY();
    regions.push_back(region);
  }
  return regions;
}

}  // namespace detail
}  // namespace lsfm
