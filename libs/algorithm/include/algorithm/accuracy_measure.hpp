//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file accuracy_measure.hpp
/// @brief Accuracy metrics for line segment detection evaluation.
///
/// Provides precision, recall, F1-score, and structural AP (sAP) metrics
/// for comparing detected line segments against ground truth, by their
/// endpoints or by the length they share.

#pragma once

#include <geometry/line.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace lsfm {

/// @brief Result of accuracy evaluation.
struct AccuracyResult {
  double precision{0};     ///< @brief True positives / (true positives + false positives).
  double recall{0};        ///< @brief True positives / (true positives + false negatives).
  double f1{0};            ///< @brief Harmonic mean of precision and recall.
  int true_positives{0};   ///< @brief Number of detected segments matching ground truth.
  int false_positives{0};  ///< @brief Number of detected segments without match.
  int false_negatives{0};  ///< @brief Number of ground truth segments without match.

  /// @brief Compute F1 from current precision and recall values.
  void compute_f1() {
    if (precision + recall > 0) {
      f1 = 2.0 * precision * recall / (precision + recall);
    } else {
      f1 = 0;
    }
  }
};

/// @brief Compute accuracy metrics for line segment detection.
///
/// Matches detected line segments to ground truth using endpoint distance.
/// A detected segment matches a ground truth segment if the sum of
/// endpoint-to-endpoint distances (best permutation) is below the threshold.
///
/// @tparam FT Floating-point type.
template <class FT>
class AccuracyMeasure {
 public:
  /// @brief Line segment type compared by this measure.
  using LineSegmentType = LineSegment<FT>;
  /// @brief List of line segments.
  using LineSegmentVector = std::vector<LineSegmentType>;

  /// @brief Construct with matching threshold.
  /// @param threshold Maximum average endpoint distance for a match (pixels).
  explicit AccuracyMeasure(double threshold = 5.0) : threshold_(threshold) {}

  /// @brief Get/set the matching threshold.
  /// @return Current threshold in pixels.
  double threshold() const { return threshold_; }

  /// @brief Set the matching threshold.
  /// @param t New threshold in pixels.
  void set_threshold(double t) { threshold_ = t; }

  /// @brief Evaluate accuracy of detected lines against ground truth.
  /// @param detected Detected line segments.
  /// @param ground_truth Ground truth line segments.
  /// @return AccuracyResult with precision, recall, and F1.
  AccuracyResult evaluate(const LineSegmentVector& detected, const LineSegmentVector& ground_truth) const {
    AccuracyResult result;
    if (ground_truth.empty() && detected.empty()) {
      result.precision = 1.0;
      result.recall = 1.0;
      result.f1 = 1.0;
      return result;
    }
    result.true_positives = static_cast<int>(match(detected, ground_truth).size());
    result.false_positives = static_cast<int>(detected.size()) - result.true_positives;
    result.false_negatives = static_cast<int>(ground_truth.size()) - result.true_positives;

    if (result.true_positives + result.false_positives > 0) {
      result.precision = static_cast<double>(result.true_positives) /
                         static_cast<double>(result.true_positives + result.false_positives);
    }
    if (result.true_positives + result.false_negatives > 0) {
      result.recall = static_cast<double>(result.true_positives) /
                      static_cast<double>(result.true_positives + result.false_negatives);
    }
    result.compute_f1();
    return result;
  }

  /// @brief Name the pairs of segments that evaluate() counts as matches.
  ///
  /// Pairs one to one: of all pairs within the threshold the nearest is taken
  /// first, and every segment of either set at most once.
  /// @param detected Detected line segments.
  /// @param ground_truth Ground truth line segments.
  /// @return Index pairs of a detected and a ground truth segment, the nearest pair first.
  std::vector<std::pair<std::size_t, std::size_t>> match(const LineSegmentVector& detected,
                                                         const LineSegmentVector& ground_truth) const {
    // Every pair within the threshold, with its distance.
    std::vector<std::tuple<double, std::size_t, std::size_t>> pairs;
    for (std::size_t gi = 0; gi < ground_truth.size(); ++gi) {
      for (std::size_t di = 0; di < detected.size(); ++di) {
        double d = segment_distance(detected[di], ground_truth[gi]);
        if (d <= threshold_) {
          pairs.emplace_back(d, gi, di);
        }
      }
    }

    // Sort by distance, greedily assign matches
    std::sort(pairs.begin(), pairs.end());

    std::vector<bool> det_matched(detected.size(), false);
    std::vector<bool> gt_matched(ground_truth.size(), false);
    std::vector<std::pair<std::size_t, std::size_t>> result;
    for (const auto& [dist, gi, di] : pairs) {
      if (!gt_matched[gi] && !det_matched[di]) {
        gt_matched[gi] = true;
        det_matched[di] = true;
        result.emplace_back(di, gi);
      }
    }
    return result;
  }

  /// @brief Compute structural AP (sAP) at multiple thresholds.
  ///
  /// Evaluates accuracy at the given thresholds and averages the AP scores.
  /// @param detected Detected line segments.
  /// @param ground_truth Ground truth line segments.
  /// @param thresholds Vector of distance thresholds to evaluate at.
  /// @return Average AP across all thresholds.
  double structural_ap(const LineSegmentVector& detected,
                       const LineSegmentVector& ground_truth,
                       const std::vector<double>& thresholds = {5, 10, 15}) const {
    if (thresholds.empty()) return 0;
    double sum = 0;
    AccuracyMeasure<FT> eval(threshold_);
    for (double t : thresholds) {
      eval.set_threshold(t);
      AccuracyResult r = eval.evaluate(detected, ground_truth);
      sum += r.f1;
    }
    return sum / static_cast<double>(thresholds.size());
  }

 private:
  double threshold_;  ///< @brief Maximum average endpoint distance for match.

  /// @brief Compute distance between two line segments.
  ///
  /// Returns the minimum of the two possible endpoint-to-endpoint
  /// distance sums (forward and reversed), averaged.
  /// @param a First segment.
  /// @param b Second segment.
  /// @return Average endpoint distance.
  static double segment_distance(const LineSegmentType& a, const LineSegmentType& b) {
    auto a_s = a.startPoint(), a_e = a.endPoint();
    auto b_s = b.startPoint(), b_e = b.endPoint();
    double d_forward = endpoint_dist(a_s, b_s) + endpoint_dist(a_e, b_e);
    double d_reverse = endpoint_dist(a_s, b_e) + endpoint_dist(a_e, b_s);
    return std::min(d_forward, d_reverse) / 2.0;
  }

  /// @brief Euclidean distance between two points.
  ///
  /// @tparam PT Point type supporting getX/getY accessors.
  /// @param a First point.
  /// @param b Second point.
  /// @return Distance in the units of the coordinates.
  template <class PT>
  static double endpoint_dist(const PT& a, const PT& b) {
    double dx = static_cast<double>(getX(a)) - static_cast<double>(getX(b));
    double dy = static_cast<double>(getY(a)) - static_cast<double>(getY(b));
    return std::sqrt(dx * dx + dy * dy);
  }
};

/// @brief Result of a comparison by length.
struct CoverageResult {
  double precision{0};         ///< @brief Share of the detected length that lies on ground truth.
  double recall{0};            ///< @brief Share of the ground truth length that is detected.
  double f1{0};                ///< @brief Harmonic mean of precision and recall.
  double detected_length{0};   ///< @brief Length of all detected segments in pixels.
  double detected_covered{0};  ///< @brief Part of detected_length that lies on ground truth.
  double truth_length{0};      ///< @brief Length of all ground truth segments in pixels.
  double truth_covered{0};     ///< @brief Part of truth_length that is detected.
};

/// @brief Compares detected line segments with ground truth by length.
///
/// A piece of a segment is covered if a segment of the other set runs beside it,
/// within a distance and an angle. Precision is the covered share of the detected
/// length, recall the covered share of the ground truth length. A line found in
/// several pieces counts for what the pieces cover, and an endpoint that lies
/// short of the annotated one costs only the missing length. The measure needs
/// ground truth that marks every line, and it does not punish a line that is
/// found twice.
///
/// @tparam FT Floating-point type.
template <class FT>
class CoverageMeasure {
 public:
  /// @brief Construct with the tolerances of a match.
  /// @param max_distance Largest distance to the line of the other segment (pixels).
  /// @param max_angle Largest angle between the two segments (degrees).
  explicit CoverageMeasure(double max_distance = 2.0, double max_angle = 10.0)
      : max_distance_(max_distance), max_angle_(max_angle) {}

  /// @brief Get the largest distance of a match.
  /// @return The distance in pixels.
  double max_distance() const { return max_distance_; }

  /// @brief Get the largest angle of a match.
  /// @return The angle in degrees.
  double max_angle() const { return max_angle_; }

  /// @brief Compare detected segments with ground truth.
  /// @param detected Detected line segments.
  /// @param ground_truth Ground truth line segments, all lines of the image.
  /// @return Lengths and their shares. All shares are 1 if both sets are empty.
  CoverageResult evaluate(const std::vector<LineSegment<FT>>& detected,
                          const std::vector<LineSegment<FT>>& ground_truth) const {
    const std::vector<Piece> found = pieces(detected);
    const std::vector<Piece> truth = pieces(ground_truth);
    std::vector<Intervals> found_covered(found.size());
    std::vector<Intervals> truth_covered(truth.size());
    const double min_cos = std::cos(max_angle_ * CV_PI / 180.0);
    for (std::size_t d = 0; d < found.size(); ++d) {
      for (std::size_t t = 0; t < truth.size(); ++t) {
        if (std::abs(found[d].dx * truth[t].dx + found[d].dy * truth[t].dy) < min_cos) continue;
        add_covered(found[d], truth[t], found_covered[d]);
        add_covered(truth[t], found[d], truth_covered[t]);
      }
    }

    CoverageResult result;
    for (std::size_t d = 0; d < found.size(); ++d) {
      result.detected_length += found[d].length;
      result.detected_covered += united_length(found_covered[d]);
    }
    for (std::size_t t = 0; t < truth.size(); ++t) {
      result.truth_length += truth[t].length;
      result.truth_covered += united_length(truth_covered[t]);
    }
    if (found.empty() && truth.empty()) {
      result.precision = result.recall = result.f1 = 1.0;
      return result;
    }
    if (result.detected_length > 0) result.precision = result.detected_covered / result.detected_length;
    if (result.truth_length > 0) result.recall = result.truth_covered / result.truth_length;
    if (result.precision + result.recall > 0) {
      result.f1 = 2.0 * result.precision * result.recall / (result.precision + result.recall);
    }
    return result;
  }

 private:
  /// @brief Start, direction and length of a segment.
  struct Piece {
    double x;       ///< @brief x coordinate of the start point.
    double y;       ///< @brief y coordinate of the start point.
    double dx;      ///< @brief x part of the direction, which has length 1.
    double dy;      ///< @brief y part of the direction.
    double length;  ///< @brief Length in pixels.
  };

  /// @brief Parts of a segment, as distances of their ends from its start.
  using Intervals = std::vector<std::pair<double, double>>;

  double max_distance_;  ///< @brief Largest distance of a match in pixels.
  double max_angle_;     ///< @brief Largest angle of a match in degrees.

  /// @brief Take the segments apart; those without a length are left out.
  /// @param segments Segments to cut into pieces.
  /// @return The pieces.
  static std::vector<Piece> pieces(const std::vector<LineSegment<FT>>& segments) {
    std::vector<Piece> result;
    result.reserve(segments.size());
    for (const auto& segment : segments) {
      const auto start = segment.startPoint(), end = segment.endPoint();
      const double x = static_cast<double>(getX(start)), y = static_cast<double>(getY(start));
      const double dx = static_cast<double>(getX(end)) - x, dy = static_cast<double>(getY(end)) - y;
      const double length = std::hypot(dx, dy);
      if (length > 0) result.push_back({x, y, dx / length, dy / length, length});
    }
    return result;
  }

  /// @brief Add the part of a segment that runs beside another one.
  /// @param segment Piece to cover.
  /// @param other Piece that may cover it.
  /// @param covered [in,out] Covered intervals of @p segment.
  void add_covered(const Piece& segment, const Piece& other, Intervals& covered) const {
    // The part between the feet of the other segment's ends.
    const double foot = (other.x - segment.x) * segment.dx + (other.y - segment.y) * segment.dy;
    const double along = (other.dx * segment.dx + other.dy * segment.dy) * other.length;
    double from = std::max(0.0, std::min(foot, foot + along));
    double to = std::min(segment.length, std::max(foot, foot + along));
    if (from >= to) return;
    // The signed distance to the line of the other segment changes evenly on the way.
    const double at_start = (segment.x - other.x) * -other.dy + (segment.y - other.y) * other.dx;
    const double slope = segment.dx * -other.dy + segment.dy * other.dx;
    if (std::abs(slope) * segment.length < 1e-9) {
      if (std::abs(at_start) > max_distance_) return;
    } else {
      const double a = (-max_distance_ - at_start) / slope;
      const double b = (max_distance_ - at_start) / slope;
      from = std::max(from, std::min(a, b));
      to = std::min(to, std::max(a, b));
      if (from >= to) return;
    }
    covered.emplace_back(from, to);
  }

  /// @brief Length of the union of intervals.
  /// @param intervals Intervals along a piece; sorted and merged in place.
  /// @return Length of the union of the intervals.
  static double united_length(Intervals& intervals) {
    std::sort(intervals.begin(), intervals.end());
    double length = 0, end = 0;
    for (const auto& [from, to] : intervals) {
      length += std::max(0.0, to - std::max(from, end));
      end = std::max(end, to);
    }
    return length;
  }
};

}  // namespace lsfm
