//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file ground_truth_match.hpp
/// @brief Error values of line segments against ground truth, and the lines that match it.
///
/// Every detected line that passes the set checks matches a ground truth line, so
/// a line can match several of them. AccuracyMeasure pairs one to one instead.

#pragma once

#include <geometry/line.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace lsfm {

/// @brief How a line differs from a ground truth line.
struct GroundTruthComparison {
  /// @brief Mean distance of the line to the infinite truth line in pixels. For a line that crosses it, the parts
  /// on the two sides are weighted by their lengths. Not a number if both ends project onto the crossing point.
  double error{0};
  double angle_diff{0};   ///< @brief Angle between the two orientations in degrees, 0 to 90.
  double length_diff{0};  ///< @brief Length of the truth line minus length of the line in pixels.
  double dist_start{0};   ///< @brief Distance of the line's start point to the infinite truth line in pixels.
  double dist_end{0};     ///< @brief Distance of the line's end point to the infinite truth line in pixels.
};

/// @brief Checks a line has to pass to match a ground truth line. An unset check is left out.
struct GroundTruthCriteria {
  std::optional<double> max_distance{1.5};  ///< @brief Largest distance of both end points in pixels.
  std::optional<double> max_angle{4.0};     ///< @brief Largest angle between the orientations in degrees.
  std::optional<double> max_error{1.0};     ///< @brief Largest error value in pixels.
};

/// @brief A line that matches a ground truth line.
struct GroundTruthMatch {
  std::size_t truth{0};            ///< @brief Index of the ground truth line.
  std::size_t line{0};             ///< @brief Index of the matching line.
  GroundTruthComparison values{};  ///< @brief Values of the pair, the end distances without their sign.
};

namespace detail {

/// @brief Angle between the orientations of two directions in radians, 0 to PI/2.
/// @param first Angle of the first direction in radians.
/// @param second Angle of the second direction in radians.
/// @return The angle, whichever way the two lines point.
inline double orientation_difference(double first, double second) {
  const double turn = std::fmod(std::fabs(first - second), CV_PI);
  return std::min(turn, CV_PI - turn);
}

/// @brief Error value of a line against a ground truth line, see GroundTruthComparison::error.
/// @param truth Ground truth line.
/// @param line Line to measure.
/// @return The error value in pixels.
inline double ground_truth_error(const LineSegment2d& truth, const LineSegment2d& line) {
  const double a = truth.distance(line.startPoint());
  const double b = truth.distance(line.endPoint());
  if (a >= 0 && b >= 0) return (a + b) / 2;
  if (a < 0 && b < 0) return std::fabs(a + b) / 2;

  // The ends lie on different sides: weight each distance by the length of its part.
  const Vec2<double> start = truth.normalLineDist(-a, line.startPoint());
  const Vec2<double> end = truth.normalLineDist(-b, line.endPoint());
  Vec2<double> crossing(0.0, 0.0);
  // Lines too close to parallel to cross have ends next to the truth line: weight them alike.
  if (!truth.intersection(line, crossing)) return (std::fabs(a) + std::fabs(b)) / 4;
  const double before = LineSegment2d(start, crossing).length();
  const double after = LineSegment2d(crossing, end).length();
  if (before + after <= 0) return std::numeric_limits<double>::quiet_NaN();
  return (std::fabs(a) * before + std::fabs(b) * after) / (2 * (before + after));
}

}  // namespace detail

/// @brief Compare a line with a ground truth line.
/// @param truth Ground truth line.
/// @param line Line to compare.
/// @return The values of the pair. The end distances are positive on the side of the truth line's normal.
inline GroundTruthComparison compare_to_truth(const LineSegment2d& truth, const LineSegment2d& line) {
  GroundTruthComparison result;
  result.error = detail::ground_truth_error(truth, line);
  result.angle_diff = detail::orientation_difference(truth.angle(), line.angle()) * 180 / CV_PI;
  result.length_diff = truth.length() - line.length();
  result.dist_start = truth.distance(line.startPoint());
  result.dist_end = truth.distance(line.endPoint());
  return result;
}

/// @brief Find for every ground truth line all lines that pass the checks.
/// @param truth Ground truth lines.
/// @param lines Detected lines.
/// @param criteria Checks a match has to pass.
/// @param max_matches Largest number of matches to collect.
/// @return The matches in the order of the truth lines, and for each in the order of the lines.
/// @throws std::length_error If there are more than max_matches matches.
inline std::vector<GroundTruthMatch> match_ground_truth(
    const std::vector<LineSegment2d>& truth,
    const std::vector<LineSegment2d>& lines,
    const GroundTruthCriteria& criteria = {},
    std::size_t max_matches = std::numeric_limits<std::size_t>::max()) {
  std::vector<double> angles;
  angles.reserve(lines.size());
  for (const auto& line : lines) angles.push_back(line.angle());
  const double max_turn = criteria.max_angle ? *criteria.max_angle * CV_PI / 180.0 : 0.0;

  std::vector<GroundTruthMatch> result;
  for (std::size_t t = 0; t < truth.size(); ++t) {
    const double angle = truth[t].angle();
    for (std::size_t l = 0; l < lines.size(); ++l) {
      // The cheap checks come first; a value that is not a number fails its check.
      if (criteria.max_distance && !(std::fabs(truth[t].distance(lines[l].startPoint())) <= *criteria.max_distance &&
                                     std::fabs(truth[t].distance(lines[l].endPoint())) <= *criteria.max_distance)) {
        continue;
      }
      if (criteria.max_angle && !(detail::orientation_difference(angle, angles[l]) <= max_turn)) continue;
      if (criteria.max_error && !(std::fabs(detail::ground_truth_error(truth[t], lines[l])) <= *criteria.max_error)) {
        continue;
      }
      if (result.size() >= max_matches) throw std::length_error("too many matches with ground truth");
      GroundTruthMatch match{t, l, compare_to_truth(truth[t], lines[l])};
      match.values.dist_start = std::fabs(match.values.dist_start);
      match.values.dist_end = std::fabs(match.values.dist_end);
      result.push_back(match);
    }
  }
  return result;
}

}  // namespace lsfm
