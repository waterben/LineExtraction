//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file GlobalRotationFilter.hpp
/// @brief Filter of line pairs by the rotation between two images.
/// The rotation is estimated from the directions and lengths of all lines, as described by
/// L. Zhang and R. Koch, "An efficient and robust line segment matching approach based on LBD
/// descriptor and pairwise geometric consistency", Journal of Visual Communication and Image
/// Representation 24(7), 2013.

#pragma once

#include <geometry/line.hpp>
#include <lfd/FeatureFilter.hpp>
#include <utility/option_manager.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <vector>

namespace lsfm {

/// @brief Rejects line pairs that do not fit the rotation between the images.
/// Two histograms over the line directions are built per image, one of the number of lines and
/// one of their accumulated length. The rotation is the shift that brings both kinds of histograms
/// closest together. The angles count only if the histograms are similar after that shift. Where
/// clearly different rotations fit nearly as well, as it happens with the right angles of
/// buildings, each of them is kept as possible. A pair is rejected if the angle between its lines
/// is far from every possible rotation, or if one of its lines is much longer than the other. If
/// the histograms are not similar, only the lengths count.
/// @tparam FT Float type for computations
/// @tparam GV Geometric vector type (e.g., std::vector<LineSegment<FT>>)
template <class FT, class GV>
class GlobalRotationFilter : public FeatureFilter<FT>, public OptionManager {
 public:
  /// @brief Float type used.
  typedef FT float_type;
  /// @brief Geometric vector type.
  typedef GV geometric_vector;
  /// @brief Geometric element type.
  typedef LineSegment<FT> geometric_type;

  using FeatureFilter<FT>::filter;

  /// @brief Construct a filter without lines.
  GlobalRotationFilter() : left_(), right_() {}

  /// @brief Estimate the possible rotations between two images and keep the lines for filtering.
  /// @param left Lines of the left image.
  /// @param right Lines of the right image.
  void train(const GV& left, const GV& right) {
    left_ = measure(left);
    right_ = measure(right);
    estimateRotations(Histograms(left_), Histograms(right_));
  }

  /// @brief Check if a pair should be rejected.
  /// @param lfIdx Index of the left line.
  /// @param rfIdx Index of the right line.
  /// @return True if the pair does not fit, or if one of its lines has no length.
  /// @throws std::out_of_range if the filter was not trained with a line of that index.
  bool filter(int lfIdx, int rfIdx) const override {
    const Direction& l = left_.at(static_cast<std::size_t>(lfIdx));
    const Direction& r = right_.at(static_cast<std::size_t>(rfIdx));
    const FT shorter = std::min(l.length, r.length);
    if (!(shorter > 0) || std::abs(l.length - r.length) > maxLengthDifference * shorter) return true;
    if (rotations_.empty()) return false;
    const FT turn = r.angle - l.angle;
    return std::none_of(rotations_.begin(), rotations_.end(),
                        [turn](FT rotation) { return smallestTurn(turn - rotation) <= maxAngleDifference; });
  }

 private:
  static constexpr std::size_t binCount = 36;  ///< @brief Bins of 10 degrees.
  static constexpr FT fullTurn = 2 * std::numbers::pi_v<FT>;
  static constexpr FT binSize = fullTurn / static_cast<FT>(binCount);
  static constexpr FT maxAngleDifference = fullTurn / 24;        ///< @brief 15 degrees.
  static constexpr FT maxLengthDifference = static_cast<FT>(4);  ///< @brief Relative to the shorter line.
  static constexpr FT maxCountDistance = static_cast<FT>(0.49);  ///< @brief For a trusted rotation.
  static constexpr FT maxLengthDistance = static_cast<FT>(0.5);  ///< @brief For a trusted rotation.
  static constexpr FT maxAmbiguity = static_cast<FT>(0.85);      ///< @brief Of the best distance to another one's.
  static constexpr FT roundingError = static_cast<FT>(0.001);    ///< @brief Distances closer than this are equal.
  static constexpr std::size_t minBinsApart = 5;                 ///< @brief From here on a rotation is another one.

  /// @brief What the filter needs of a line.
  struct Direction {
    FT angle{0};   ///< @brief Direction in radians.
    FT length{0};  ///< @brief Length in pixels.
  };

  typedef std::array<FT, binCount> Histogram;

  /// @brief The two direction histograms of an image, each with the sum 1.
  struct Histograms {
    /// @brief Collect the histograms.
    /// @param lines The lines of the image. The ones without a length have no direction and are left out.
    explicit Histograms(const std::vector<Direction>& lines) {
      FT number = 0, sum = 0;
      for (const Direction& l : lines) {
        if (!(l.length > 0)) continue;
        const std::size_t bin = binOf(l.angle);
        count[bin] += 1;
        length[bin] += l.length;
        number += 1;
        sum += l.length;
      }
      if (!(number > 0)) return;
      empty = false;
      count = smooth(count, number);
      length = smooth(length, sum);
    }

    /// @brief Normalize a histogram and spread each bin over its neighbors, so that a small change of a direction near
    /// a bin's border changes little.
    /// @param h The histogram.
    /// @param sum The sum of its bins.
    /// @return The smoothed histogram with the sum 1.
    static Histogram smooth(const Histogram& h, FT sum) {
      Histogram ret{};
      for (std::size_t i = 0; i != binCount; ++i)
        ret[i] = (h[(i + binCount - 1) % binCount] + 2 * h[i] + h[(i + 1) % binCount]) / (4 * sum);
      return ret;
    }

    Histogram count{};   ///< @brief Share of the lines per direction.
    Histogram length{};  ///< @brief Share of the accumulated length per direction.
    bool empty{true};    ///< @brief No line has a direction.
  };

  std::vector<Direction> left_;   ///< @brief Lines of the left image.
  std::vector<Direction> right_;  ///< @brief Lines of the right image.
  std::vector<FT> rotations_{};   ///< @brief Possible rotations from left to right in radians; none if unknown.

  /// @brief Bring an angle into the range from -pi to pi.
  /// @param angle Angle in radians.
  /// @return The same direction within the range.
  static FT wrap(FT angle) { return std::remainder(angle, fullTurn); }

  /// @brief Get std::abs(wrap(angle)), bit for bit, for an angle of at most one and a half turns. filter() runs once
  /// per pair of lines, where std::remainder costs more than all the rest; both subtractions here are exact as well.
  /// @param angle Difference of two directions and the rotation, each from -pi to pi.
  /// @return The size of the smallest turn that does the same, from 0 to pi.
  static FT smallestTurn(FT angle) {
    const FT size = std::abs(angle);
    return std::min(size, std::abs(size - fullTurn));
  }

  /// @brief Get the bin of a direction. The bins are centered on the multiples of their size, so
  /// that horizontal and vertical lines, the most frequent ones, lie far from the bins' borders.
  /// @param angle Direction in radians.
  /// @return Index of the bin.
  static std::size_t binOf(FT angle) {
    const int bin = static_cast<int>(std::lround(wrap(angle) / binSize));
    return static_cast<std::size_t>(bin + static_cast<int>(binCount)) % binCount;
  }

  /// @brief Get direction and length of each line.
  /// @param lines The lines of an image.
  /// @return One entry per line, with the length 0 if the line has no direction.
  static std::vector<Direction> measure(const GV& lines) {
    std::vector<Direction> ret;
    ret.reserve(lines.size());
    for (const auto& l : lines) {
      Direction d;
      if (!l.empty() && std::isfinite(l.length()) && std::isfinite(l.angle())) {
        d.angle = l.angle();
        d.length = l.length();
      }
      ret.push_back(d);
    }
    return ret;
  }

  /// @brief Get the Euclidean distance of a histogram to another one that is turned back by some bins.
  /// @param left The histogram of the left image.
  /// @param right The histogram of the right image.
  /// @param shift Number of bins to turn the right histogram back by.
  /// @return The distance, 0 for equal histograms.
  static FT distance(const Histogram& left, const Histogram& right, std::size_t shift) {
    FT sum = 0;
    for (std::size_t i = 0; i != binCount; ++i) {
      const FT d = left[i] - right[(i + shift) % binCount];
      sum += d * d;
    }
    return std::sqrt(sum);
  }

  /// @brief Find the rotations with similar histograms.
  /// The best one is possible if the histograms are similar enough after it. Then another one, at
  /// least minBinsApart bins away, is possible too if its distance comes close to that of the best.
  /// @param left Histograms of the left image.
  /// @param right Histograms of the right image.
  void estimateRotations(const Histograms& left, const Histograms& right) {
    rotations_.clear();
    if (left.empty || right.empty) return;

    std::array<FT, binCount> distances{};
    for (std::size_t shift = 0; shift != binCount; ++shift)
      distances[shift] = distance(left.count, right.count, shift) + distance(left.length, right.length, shift);
    const std::size_t best =
        static_cast<std::size_t>(std::min_element(distances.begin(), distances.end()) - distances.begin());
    if (distance(left.count, right.count, best) >= maxCountDistance ||
        distance(left.length, right.length, best) >= maxLengthDistance)
      return;
    rotations_.push_back(wrap(static_cast<FT>(best) * binSize));

    // the bins from minBinsApart above the best one to minBinsApart below it, around the circle
    for (std::size_t i = minBinsApart; i <= binCount - minBinsApart; ++i) {
      const std::size_t shift = (best + i) % binCount;
      if (distances[best] + roundingError >= maxAmbiguity * distances[shift])
        rotations_.push_back(wrap(static_cast<FT>(shift) * binSize));
    }
  }
};

}  // namespace lsfm
