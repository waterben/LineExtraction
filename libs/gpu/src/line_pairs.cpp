//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "line_reach.hpp"
#include <gpu/detail/line_pair_inputs.hpp>
#include <lfd/MotionLineFilter.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

namespace lsfm {
namespace detail {

namespace {

constexpr int kHeightBins = 12;                   // the default of StereoLineFilter, which its matcher uses
constexpr unsigned int kAngleBins = kMotionBins;  // unsigned, as in MotionLineFilter
constexpr float kBinDegrees = 30.0F;
constexpr int kWordBits = 64;

/// @brief The most bins from the origin a line of the new frame may reach.
///
/// `pixelOfLine` adds up steps between the edges of the bins. From some 5000 bins on a step can be lost in the rounding
/// of a `float`, and then it does not end.
constexpr float kMaxBins = 4096.0F;

static_assert(kMotionBins * kMotionBins <= kMotionCellWords * kWordBits);

using Cells = std::vector<std::pair<int, int>>;

void check_lines(const std::vector<LineSegment2f>& lines, const std::string& who) {
  for (std::size_t i = 0; i != lines.size(); ++i) check_line_reach(who, lines[i], i, 0.0);
}

/// @brief The bin of the direction of a line of the motion filter.
int angle_bin(float angle) { return static_cast<int>(static_cast<unsigned int>(angle / kBinDegrees) % kAngleBins); }

/// @brief The end points of a line in units of cells: `cells` of them are as long as the image.
struct Ends {
  float x1, y1, x2, y2;
  Ends(const LineSegment2f& line, const MotionFilterSpec& spec, int cells)
      : x1(getX(line.startPoint()) / static_cast<float>(spec.width) * static_cast<float>(cells)),
        y1(getY(line.startPoint()) / static_cast<float>(spec.height) * static_cast<float>(cells)),
        x2(getX(line.endPoint()) / static_cast<float>(spec.width) * static_cast<float>(cells)),
        y2(getY(line.endPoint()) / static_cast<float>(spec.height) * static_cast<float>(cells)) {}
  [[nodiscard]] float largest() const { return std::max({x1, y1, x2, y2}); }
};

/// @brief The values of a line of either frame but for its bins.
MotionLine motion_line(const LineSegment2f& line) {
  const Vec2f begin = line.startPoint();
  const Vec2f end = line.endPoint();
  MotionLine data;
  data.angle = line.anglef();
  data.begin_x = getX(begin);
  data.begin_y = getY(begin);
  data.end_x = getX(end);
  data.end_y = getY(end);
  return data;
}

void add_cell(int x, int y, MotionLine& line) {
  const int cell = x * kMotionBins + y;
  line.cells[cell / kWordBits] |= std::uint64_t{1} << (cell % kWordBits);
}

}  // namespace

void check_stereo_lines(const std::vector<LineSegment2f>& lines, const char* side) {
  check_lines(lines, std::string("SwitchedStereoLineFilter (") + side + " image)");
}

std::vector<StereoLine> stereo_lines(const std::vector<LineSegment2f>& lines, const StereoFilterSpec& spec) {
  const float bin_height = static_cast<float>(spec.height) / static_cast<float>(kHeightBins);
  std::vector<StereoLine> result;
  result.reserve(lines.size());
  for (const LineSegment2f& line : lines) {
    const Vec2f begin = line.startPoint();
    const Vec2f end = line.endPoint();
    StereoLine data;
    data.begin_y = getY(begin);
    data.end_y = getY(end);
    data.middle_x = (getX(begin) + getX(end)) / 2.0F;
    data.angle = line.anglef();
    data.overlap = std::abs(data.end_y - data.begin_y) * spec.min_y_overlap;
    const int bins[] = {static_cast<int>(data.begin_y / bin_height), static_cast<int>(data.end_y / bin_height)};
    data.first_bin = std::clamp(std::min(bins[0], bins[1]), 0, kHeightBins);
    data.end_bin = std::clamp(std::max(bins[0], bins[1]) + 1, 0, kHeightBins);
    data.quadrant = static_cast<int>(data.angle / 90.0F) % 4;
    result.push_back(data);
  }
  return result;
}

void check_current_lines(const std::vector<LineSegment2f>& current, const MotionFilterSpec& spec) {
  check_lines(current, "SwitchedMotionLineFilter (new frame)");
  for (std::size_t i = 0; i != current.size(); ++i) {
    if (Ends(current[i], spec, kMotionBins).largest() > kMaxBins) {
      throw std::invalid_argument("SwitchedMotionLineFilter (new frame) got line " + std::to_string(i) +
                                  " that reaches beyond 4096 bins from the origin");
    }
  }
}

std::vector<MotionLine> current_motion_lines(const std::vector<LineSegment2f>& current, const MotionFilterSpec& spec) {
  std::vector<MotionLine> result;
  result.reserve(current.size());
  Cells crossed;
  for (const LineSegment2f& line : current) {
    MotionLine data = motion_line(line);
    for (int step = -1; step <= 1; ++step) {
      // The neighbor before bin 0 is the last one.
      data.angle_bins |= 1U << (static_cast<unsigned int>(angle_bin(data.angle) + kMotionBins + step) % kAngleBins);
    }
    const Ends ends(line, spec, kMotionBins);
    crossed.clear();
    pixelOfLine(ends.x1, ends.y1, ends.x2, ends.y2, crossed);
    for (const auto& [x, y] : crossed) {
      for (int nx = std::max(0, x - 1); nx <= std::min(kMotionBins - 1, x + 1); ++nx) {
        for (int ny = std::max(0, y - 1); ny <= std::min(kMotionBins - 1, y + 1); ++ny) add_cell(nx, ny, data);
      }
    }
    result.push_back(data);
  }
  return result;
}

std::vector<MotionLine> previous_motion_lines(const std::vector<LineSegment2f>& previous,
                                              const Vec2f& movement,
                                              const MotionFilterSpec& spec) {
  if (!std::isfinite(getX(movement)) || !std::isfinite(getY(movement))) {
    throw std::invalid_argument("SwitchedMotionLineFilter needs a finite movement");
  }
  check_lines(previous, "SwitchedMotionLineFilter (previous frame)");
  std::vector<LineSegment2f> moved;
  moved.reserve(previous.size());
  for (const LineSegment2f& line : previous) {
    moved.emplace_back(Vec2f(getX(line.startPoint()) + getX(movement), getY(line.startPoint()) + getY(movement)),
                       Vec2f(getX(line.endPoint()) + getX(movement), getY(line.endPoint()) + getY(movement)));
  }
  check_lines(moved, "SwitchedMotionLineFilter (previous frame, moved)");

  std::vector<MotionLine> result;
  result.reserve(moved.size());
  Cells crossed;
  for (std::size_t i = 0; i != moved.size(); ++i) {
    const auto refuse = [i] {
      throw std::invalid_argument("SwitchedMotionLineFilter got line " + std::to_string(i) +
                                  " of the previous frame that leaves the grid of bins after the movement");
    };
    MotionLine data = motion_line(moved[i]);
    data.angle_bins = 1U << static_cast<unsigned int>(angle_bin(data.angle));
    const Ends ends(moved[i], spec, kMotionBins - 1);
    if (ends.largest() >= static_cast<float>(kMotionBins)) refuse();
    crossed.clear();
    pixelOfLine(ends.x1, ends.y1, ends.x2, ends.y2, crossed);
    for (const auto& [x, y] : crossed) {
      // The rounding of a step can leave the grid where the end points do not.
      if (x < 0 || x >= kMotionBins || y < 0 || y >= kMotionBins) refuse();
      add_cell(x, y, data);
    }
    result.push_back(data);
  }
  return result;
}

}  // namespace detail
}  // namespace lsfm
