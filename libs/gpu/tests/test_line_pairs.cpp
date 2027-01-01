//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_pairs.cpp
/// @brief Tests of what a device compares of two lines, run on the host against the line filters of `lib_lfd`

#include <geometry/line.hpp>
#include <gpu/detail/line_pair_inputs.hpp>
#include <gpu/line_filter.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using lsfm::LineSegment2f;
using lsfm::Vec2f;
using Lines = std::vector<LineSegment2f>;
using Pairs = std::vector<std::pair<int, int>>;

constexpr int kWidth = 640;
constexpr int kHeight = 480;

LineSegment2f line(float x1, float y1, float x2, float y2) { return LineSegment2f(lsfm::Vec4f(x1, y1, x2, y2)); }

Lines shifted(const Lines& lines, float x, float y) {
  Lines result;
  for (const LineSegment2f& l : lines) {
    const Vec2f a = l.startPoint();
    const Vec2f b = l.endPoint();
    result.push_back(line(a.x() + x, a.y() + y, b.x() + x, b.y() + y));
  }
  return result;
}

/// @brief The pairs the test of a device keeps, by the loop the device runs.
template <class Line, class Limits>
Pairs kept(const std::vector<Line>& first, const std::vector<Line>& second, const Limits& limits) {
  Pairs pairs;
  for (std::size_t i = 0; i != first.size(); ++i) {
    for (std::size_t j = 0; j != second.size(); ++j) {
      if (lsfm::detail::is_pair(first[i], second[j], limits)) {
        pairs.emplace_back(static_cast<int>(i), static_cast<int>(j));
      }
    }
  }
  return pairs;
}

Pairs indices(const lsfm::LinePairs& list) {
  Pairs pairs;
  for (const auto& match : list) pairs.emplace_back(match.queryIdx, match.matchIdx);
  return pairs;
}

lsfm::BackendPolicy cpu_policy() {
  lsfm::BackendPolicy policy;
  policy.mode = lsfm::BackendMode::kCpu;
  return policy;
}

#if defined(LSFM_FAST_MATH)
/// @brief Whether the device's test gives both answers for a pair when its lines and the limits move by less than a
/// hundredth of a pixel or of a degree.
bool on_a_limit(const LineSegment2f& left, const LineSegment2f& right, const lsfm::StereoFilterSpec& spec) {
  cv::RNG rng(11);
  const auto nudge = [&rng] { return rng.uniform(-0.001F, 0.001F); };
  const auto nudged = [&nudge](const LineSegment2f& l) {
    const Vec2f a = l.startPoint();
    const Vec2f b = l.endPoint();
    return Lines{line(a.x() + nudge(), a.y() + nudge(), b.x() + nudge(), b.y() + nudge())};
  };
  bool kept_once = false;
  bool refused_once = false;
  for (int trial = 0; trial != 500 && !(kept_once && refused_once); ++trial) {
    lsfm::StereoFilterSpec near = spec;
    near.min_y_overlap += 0.01F * nudge();
    const lsfm::detail::StereoLimits limits{spec.max_disparity + nudge(), spec.angle_th + nudge()};
    const bool keeps = lsfm::detail::is_pair(lsfm::detail::stereo_lines(nudged(left), near).front(),
                                             lsfm::detail::stereo_lines(nudged(right), near).front(), limits);
    (keeps ? kept_once : refused_once) = true;
  }
  return kept_once && refused_once;
}

/// @brief The same for a pair of the motion filter.
bool on_a_limit(const LineSegment2f& current,
                const LineSegment2f& previous,
                const lsfm::MotionFilterSpec& spec,
                const Vec2f& movement) {
  cv::RNG rng(11);
  const auto nudge = [&rng] { return rng.uniform(-0.001F, 0.001F); };
  const auto nudged = [&nudge](const LineSegment2f& l) {
    const Vec2f a = l.startPoint();
    const Vec2f b = l.endPoint();
    return Lines{line(a.x() + nudge(), a.y() + nudge(), b.x() + nudge(), b.y() + nudge())};
  };
  bool kept_once = false;
  bool refused_once = false;
  for (int trial = 0; trial != 500 && !(kept_once && refused_once); ++trial) {
    const lsfm::detail::MotionLimits limits{spec.angle_th + nudge(), spec.max_distance + nudge()};
    const Vec2f moved(movement.x() + nudge(), movement.y() + nudge());
    const bool keeps =
        lsfm::detail::is_pair(lsfm::detail::current_motion_lines(nudged(current), spec).front(),
                              lsfm::detail::previous_motion_lines(nudged(previous), moved, spec).front(), limits);
    (keeps ? kept_once : refused_once) = true;
  }
  return kept_once && refused_once;
}
#endif

/// @brief Expect the device's test to keep the pairs of the filter. With fast-math, as `--config=release` builds,
/// the two round a value differently, so a pair right on a limit may be kept by one of them alone.
void expect_filter_pairs(const Pairs& device,
                         const Pairs& filter,
                         [[maybe_unused]] const Lines& left,
                         [[maybe_unused]] const Lines& right,
                         [[maybe_unused]] const lsfm::StereoFilterSpec& spec) {
#if defined(LSFM_FAST_MATH)
  Pairs differing;
  std::set_symmetric_difference(device.begin(), device.end(), filter.begin(), filter.end(),
                                std::back_inserter(differing));
  for (const auto& [i, j] : differing) {
    EXPECT_TRUE(on_a_limit(left[static_cast<std::size_t>(i)], right[static_cast<std::size_t>(j)], spec))
        << "lines " << i << " and " << j;
  }
#else
  EXPECT_EQ(device, filter);
#endif
}

/// @brief Lines on whole pixels of a coarse raster, where many ends, middles and bins fall together, and in steps of
/// 15 degrees, on the edges of the bins of the direction.
Lines raster_lines(int count, std::uint64_t seed) {
  cv::RNG rng(seed);
  Lines lines;
  while (static_cast<int>(lines.size()) != count) {
    const float x = static_cast<float>(rng.uniform(-2, 34) * 20);
    const float y = static_cast<float>(rng.uniform(-2, 26) * 20);
    if (lines.size() % 2 == 0) {
      const float x2 = x + static_cast<float>(rng.uniform(-3, 4) * 20);
      const float y2 = y + static_cast<float>(rng.uniform(-3, 4) * 20);
      if (x != x2 || y != y2) lines.push_back(line(x, y, x2, y2));
    } else {
      const float angle = static_cast<float>(rng.uniform(0, 24)) * 0.26179939F;
      lines.push_back(line(x, y, x + 50.0F * std::cos(angle), y + 50.0F * std::sin(angle)));
    }
  }
  return lines;
}

TEST(LinePairs, TheStereoTestKeepsThePairsOfStereoLineFilter) {
  const Lines left = raster_lines(500, 1);
  Lines right = raster_lines(500, 2);
  const Lines moved = shifted(left, -20.0F, 0.0F);
  right.insert(right.end(), moved.begin(), moved.end());
  for (const int height : {kHeight, 100, 7}) {
    for (const auto& [disparity, angle, overlap] : std::vector<std::tuple<float, float, float>>{
             {10000.0F, 45.0F, 0.5F}, {20.0F, 15.0F, 1.0F}, {0.0F, 360.0F, 0.01F}, {60.0F, 0.5F, 0.25F}}) {
      SCOPED_TRACE("height " + std::to_string(height) + ", disparity " + std::to_string(disparity));
      const lsfm::StereoFilterSpec spec{height, disparity, angle, overlap};
      lsfm::SwitchedStereoLineFilter filter(spec, cpu_policy(), lsfm::BackendContext());
      const Pairs expected = indices(filter.candidates(left, right));
      EXPECT_FALSE(expected.empty());
      expect_filter_pairs(kept(lsfm::detail::stereo_lines(left, spec), lsfm::detail::stereo_lines(right, spec),
                               lsfm::detail::StereoLimits{disparity, angle}),
                          expected, left, right, spec);
    }
  }
}

TEST(LinePairs, TheMotionTestComparesDirectionsAcrossZeroDegrees) {
  // Directions of 1 and 359 degrees, 2 apart, in the last and the first bin.
  const lsfm::MotionFilterSpec spec{kWidth, kHeight, 3.0F, 0.0F};
  const auto current = lsfm::detail::current_motion_lines({line(100.0F, 100.0F, 200.0F, 101.75F)}, spec);
  const auto previous =
      lsfm::detail::previous_motion_lines({line(100.0F, 101.75F, 200.0F, 100.0F)}, Vec2f(0.0F, 0.0F), spec);
  EXPECT_TRUE(lsfm::detail::is_pair(current[0], previous[0], lsfm::detail::MotionLimits{3.0F, 0.0F}));
  EXPECT_FALSE(lsfm::detail::is_pair(current[0], previous[0], lsfm::detail::MotionLimits{1.0F, 0.0F}));
}

TEST(LinePairs, TheMotionTestKeepsThePairsOfMotionLineFilter) {
  const Lines current = raster_lines(500, 3);
  Lines previous = raster_lines(500, 4);
  const Lines moved = shifted(current, -7.0F, -11.0F);
  previous.insert(previous.end(), moved.begin(), moved.end());
  // At 0 degrees a direction of 360 equals one of 0. The distances are those of whole steps of the raster.
  for (const auto& [angle, distance] : std::vector<std::pair<float, float>>{{0.0F, 200.0F},
                                                                            {5.0F, 0.0F},
                                                                            {15.0F, 20.0F},
                                                                            {30.0F, 60.0F},
                                                                            {100.0F, 100.0F},
                                                                            {360.0F, 1.0F},
                                                                            {360.0F, 0.0F}}) {
    for (const Vec2f& movement : {Vec2f(0.0F, 0.0F), Vec2f(7.0F, 3.0F), Vec2f(-300.0F, -40.0F)}) {
      SCOPED_TRACE("angle " + std::to_string(angle) + ", distance " + std::to_string(distance) + ", movement in x " +
                   std::to_string(movement.x()));
      const lsfm::MotionFilterSpec spec{kWidth, kHeight, angle, distance};
      lsfm::SwitchedMotionLineFilter filter(spec, cpu_policy(), lsfm::BackendContext());
      const Pairs expected = indices(filter.candidates(current, previous, movement));
      EXPECT_FALSE(expected.empty());
      const Pairs device = kept(lsfm::detail::current_motion_lines(current, spec),
                                lsfm::detail::previous_motion_lines(previous, movement, spec),
                                lsfm::detail::MotionLimits{angle, distance});
#if defined(LSFM_FAST_MATH)
      Pairs differing;
      std::set_symmetric_difference(device.begin(), device.end(), expected.begin(), expected.end(),
                                    std::back_inserter(differing));
      for (const auto& [i, j] : differing) {
        EXPECT_TRUE(on_a_limit(current[static_cast<std::size_t>(i)], previous[static_cast<std::size_t>(j)], spec,
                               movement))
            << "lines " << i << " and " << j;
      }
#else
      EXPECT_EQ(device, expected);
#endif
    }
  }
}

}  // namespace
