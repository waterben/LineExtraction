//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "cpu_pairs.hpp"

#include <lfd/MotionLineFilter.hpp>
#include <lfd/StereoLineFilter.hpp>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace lsfm {
namespace detail {

namespace {

using Lines = std::vector<LineSegment2f>;

[[noreturn]] void refuse(const std::string& who, const char* what) {
  throw std::invalid_argument(who + " needs " + what);
}

}  // namespace

CpuPairs stereo_pairs_on_cpu(const Lines& left, const Lines& right, const StereoFilterSpec& spec) {
  StereoLineFilter<float, Lines> filter(spec.height, spec.max_disparity, spec.angle_th, spec.min_y_overlap);
  CpuPairs kept;
  filter.create(left, right, kept.pairs, kept.first_counts, kept.second_counts);
  return kept;
}

CpuPairs motion_pairs_on_cpu(const Lines& current,
                             const Lines& previous,
                             const Vec2f& movement,
                             const MotionFilterSpec& spec) {
  MotionLineFilter<float, Lines> filter(spec.max_distance, spec.angle_th, spec.width, spec.height);
  CpuPairs kept;
  filter.create(current, previous, std::make_pair(getX(movement), getY(movement)), kept.pairs, kept.first_counts,
                kept.second_counts);
  return kept;
}

void check_spec(const std::string& who, const StereoFilterSpec& spec) {
  if (spec.height < 1) refuse(who, "an image height of at least 1");
  if (!std::isfinite(spec.max_disparity) || spec.max_disparity < 0) refuse(who, "a finite max_disparity of at least 0");
  if (!std::isfinite(spec.angle_th) || spec.angle_th <= 0) refuse(who, "a finite angle_th above 0");
  if (!(spec.min_y_overlap > 0 && spec.min_y_overlap <= 1)) refuse(who, "a min_y_overlap above 0 and at most 1");
}

void check_spec(const std::string& who, const MotionFilterSpec& spec) {
  if (spec.width < 1 || spec.height < 1) refuse(who, "an image size of at least 1x1");
  if (!std::isfinite(spec.angle_th) || spec.angle_th < 0) refuse(who, "a finite angle_th of at least 0");
  if (!std::isfinite(spec.max_distance) || spec.max_distance < 0) refuse(who, "a finite max_distance of at least 0");
}

}  // namespace detail
}  // namespace lsfm
