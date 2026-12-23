//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file LineGraphDescriptor.hpp
/// @brief Describes a line segment by the segments around it.

#pragma once

#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lsd/line_graph.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <numbers>
#include <numeric>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lsfm {

/// @brief Helpers shared by the headers that work on line graphs.
namespace detail {

/// @brief A segment with the direction its graph edge gives it, in double precision.
struct OrientedSegment {
  /// @brief Column of the midpoint, in pixels.
  double x{0};
  /// @brief Row of the midpoint, in pixels.
  double y{0};
  /// @brief Direction of the edge in radians, as atan2 returns it.
  double angle{0};
  /// @brief Length in pixels, 0 for a segment that has no usable geometry.
  double length{0};
};

/// @brief Give every segment the direction of its graph edge.
///
/// The direction runs from the segment's start point to its end point, and the
/// other way where the edge is reversed. A segment with a coordinate that is not
/// finite, or without a length, is returned with all values 0.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the segments.
/// @param segments The segments.
/// @param graph The graph of these segments, edge `i` belonging to segment `i`.
/// @return One oriented segment per segment, in the same order.
/// @throws std::invalid_argument When the graph does not have one edge per segment.
template <class FT, template <class> class LPT>
std::vector<OrientedSegment> orientSegments(const std::vector<LineSegment<FT, LPT>>& segments,
                                            const LineGraph<FT>& graph) {
  if (graph.edges().size() != segments.size())
    throw std::invalid_argument("line graph: " + std::to_string(segments.size()) + " segments, but " +
                                std::to_string(graph.edges().size()) + " edges");
  std::vector<OrientedSegment> ret(segments.size());
  for (std::size_t i = 0; i != segments.size(); ++i) {
    auto from = segments[i].startPoint();
    auto to = segments[i].endPoint();
    if (graph.edges()[i].reversed) std::swap(from, to);
    const double from_x = static_cast<double>(getX(from)), from_y = static_cast<double>(getY(from));
    const double to_x = static_cast<double>(getX(to)), to_y = static_cast<double>(getY(to));
    const double length = std::hypot(to_x - from_x, to_y - from_y);
    // A coordinate that is not finite leaves no finite length.
    if (!(std::isfinite(length) && length > 0)) continue;
    ret[i] = {(from_x + to_x) / 2, (from_y + to_y) / 2, std::atan2(to_y - from_y, to_x - from_x), length};
  }
  return ret;
}

}  // namespace detail

/// @brief Settings of LineGraphDescriptor.
/// @tparam FT Floating-point type.
template <class FT>
struct LineGraphDescriptorOptions {
  /// @brief Distance between midpoints below which a segment is a neighbor, in pixels.
  FT radius{100};
  /// @brief Number of distance rings, each reaching twice as far as the one inside it.
  int rings{3};
  /// @brief Number of bins of the direction in which a neighbor lies.
  int position_bins{8};
  /// @brief Number of bins of the direction of a neighbor.
  int direction_bins{8};
  /// @brief Shortest segment that counts as a neighbor, in pixels.
  FT min_length{8};

  /// @brief Compare two settings.
  /// @param other The settings to compare with.
  /// @return True when every value is the same.
  bool operator==(const LineGraphDescriptorOptions& other) const = default;
};

/// @brief Describes each segment of a line graph by the segments around it.
///
/// The neighbors of a segment are the segments of at least `min_length` whose
/// midpoints lie more than 1 pixel and less than `radius` from its midpoint.
/// They need not share a node with it. Each one adds the square root of its
/// length to a histogram over three values:
/// - the distance ring: ring `i` ends at `radius / 2^(rings - 1 - i)`, and the
///   first ring also takes everything nearer. A neighbor falls into one ring.
/// - the direction in which the neighbor lies, seen from the segment's
///   direction, shared linearly between the two nearest of the circular bins.
/// - the direction of the neighbor against the segment's direction, shared in
///   the same way.
///
/// The row is the element-wise square root of the histogram, scaled to unit
/// length. The graph gives every segment its direction, so the row does not
/// change when the image is turned or moved, but it does change with the scale.
/// Rows are compared by their Euclidean distance.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the segments.
template <class FT, template <class> class LPT = Vec2>
class LineGraphDescriptor {
 public:
  /// @brief Segment type.
  typedef LineSegment<FT, LPT> Segment;
  /// @brief Vector of segments.
  typedef std::vector<Segment> SegmentVector;

  /// @brief Create a descriptor.
  /// @param options The settings.
  /// @throws std::invalid_argument When a setting is outside its range.
  explicit LineGraphDescriptor(const LineGraphDescriptorOptions<FT>& options = LineGraphDescriptorOptions<FT>())
      : options_(options) {
    if (!(std::isfinite(options.radius) && options.radius > 1))
      throw std::invalid_argument("line graph descriptor: radius must be finite and > 1");
    if (!(std::isfinite(options.min_length) && options.min_length >= 0))
      throw std::invalid_argument("line graph descriptor: min_length must be finite and >= 0");
    if (options.rings < 1 || options.position_bins < 1 || options.direction_bins < 1)
      throw std::invalid_argument("line graph descriptor: rings, position_bins and direction_bins must be >= 1");
    // The size is the number of columns of a cv::Mat, an int.
    constexpr int kMax = std::numeric_limits<int>::max();
    if (options.position_bins > kMax / options.rings ||
        options.direction_bins > kMax / (options.rings * options.position_bins))
      throw std::invalid_argument("line graph descriptor: rings * position_bins * direction_bins is too large");
  }

  /// @brief Get the settings.
  /// @return The settings.
  const LineGraphDescriptorOptions<FT>& options() const { return options_; }

  /// @brief Get the number of elements of one descriptor.
  /// @return rings * position_bins * direction_bins.
  std::size_t size() const {
    return static_cast<std::size_t>(options_.rings) * static_cast<std::size_t>(options_.position_bins) *
           static_cast<std::size_t>(options_.direction_bins);
  }

  /// @brief Describe every segment.
  ///
  /// A segment shorter than `min_length` is described, though it is nobody's
  /// neighbor. The row of a segment without neighbors is all zero, and so is
  /// the row of a segment with a coordinate that is not finite or without a
  /// length; such a segment is nobody's neighbor either.
  /// @param segments The segments.
  /// @param graph The graph of these segments, edge `i` belonging to segment `i`.
  /// @return A CV_32F matrix with one row per segment and size() columns, also
  ///   when there are no segments.
  /// @throws std::invalid_argument When the graph does not have one edge per segment.
  cv::Mat compute(const SegmentVector& segments, const LineGraph<FT>& graph) const {
    std::vector<std::size_t> all(segments.size());
    std::iota(all.begin(), all.end(), std::size_t{0});
    return compute(segments, graph, all);
  }

  /// @brief Describe some of the segments by all segments around them.
  /// @param segments The segments.
  /// @param graph The graph of these segments, edge `i` belonging to segment `i`.
  /// @param index Indices of the segments to describe.
  /// @return A CV_32F matrix with one row per entry of `index`, the same as in the matrix of all segments.
  /// @throws std::invalid_argument When the graph does not have one edge per segment.
  /// @throws std::out_of_range When an index names no segment.
  cv::Mat compute(const SegmentVector& segments,
                  const LineGraph<FT>& graph,
                  const std::vector<std::size_t>& index) const {
    const std::vector<detail::OrientedSegment> oriented = detail::orientSegments(segments, graph);
    // A detection can hold many more short segments than long ones.
    std::vector<detail::OrientedSegment> neighbors;
    std::copy_if(oriented.begin(), oriented.end(), std::back_inserter(neighbors), [this](const auto& segment) {
      return segment.length > 0 && segment.length >= static_cast<double>(options_.min_length);
    });
    // Checked here, as the loop below reads without checking.
    for (const std::size_t i : index)
      if (i >= oriented.size())
        throw std::out_of_range("line graph descriptor: there is no segment " + std::to_string(i));
    cv::Mat ret(static_cast<int>(index.size()), static_cast<int>(size()), CV_32F, cv::Scalar(0));
    cv::parallel_for_(cv::Range(0, ret.rows), [&](const cv::Range& range) {
      std::vector<double> histogram(size());
      for (int i = range.start; i != range.end; ++i) {
        const detail::OrientedSegment& center = oriented[index[static_cast<std::size_t>(i)]];
        if (!(center.length > 0)) continue;
        std::fill(histogram.begin(), histogram.end(), 0.0);
        accumulate(center, neighbors, histogram);
        normalize(histogram, std::span<float>(ret.ptr<float>(i), histogram.size()));
      }
    });
    return ret;
  }

 private:
  /// @brief A circular value shared between two neighboring bins.
  struct SoftBin {
    /// @brief Bin below the value.
    int lower{0};
    /// @brief Bin above the value, 0 after the last one.
    int upper{0};
    /// @brief Share of the upper bin, from 0 to 1.
    double fraction{0};
  };

  /// @brief Share an angle between two bins of a full circle.
  /// @param angle The angle in radians, less than two full turns in either direction.
  /// @param bins Number of bins.
  /// @return The two bins and the share of the upper one.
  static SoftBin softBin(double angle, int bins) {
    const double count = bins;
    double value = angle / (2 * std::numbers::pi) * count;
    if (value >= count) value -= count;
    if (value <= -count) value += count;
    // Adding the count to a tiny negative value can round to the count itself,
    // which is the first bin again.
    if (value < 0) value += count;
    const int base = static_cast<int>(value);
    const int lower = base == bins ? 0 : base;
    return {lower, lower + 1 == bins ? 0 : lower + 1, value - base};
  }

  /// @brief Add all neighbors of one segment to its histogram.
  /// @param center The segment to describe.
  /// @param neighbors All segments that count as neighbors. The segment itself may be among them, as it is too near.
  /// @param histogram Ring by ring, position bin by position bin, direction bin by direction bin.
  void accumulate(const detail::OrientedSegment& center,
                  const std::vector<detail::OrientedSegment>& neighbors,
                  std::vector<double>& histogram) const {
    const double radius = static_cast<double>(options_.radius);
    // Most segments are out of reach, which the square tells without a root. The margin leaves every case that
    // rounding could decide to the exact test.
    const double outside = radius * radius * (1 + 1e-9);
    for (const detail::OrientedSegment& other : neighbors) {
      const double dx = other.x - center.x, dy = other.y - center.y;
      const double square = dx * dx + dy * dy;
      if (square > outside) continue;
      const double distance = std::sqrt(square);
      if (!(distance > 1 && distance < radius)) continue;
      int ring = options_.rings - 1;
      for (double inner = radius / 2; ring > 0 && distance < inner; inner /= 2) --ring;
      add(ring, softBin(std::atan2(dy, dx) - center.angle, options_.position_bins),
          softBin(other.angle - center.angle, options_.direction_bins), std::sqrt(other.length), histogram);
    }
  }

  /// @brief Add one neighbor to a histogram.
  /// @param ring Distance ring of the neighbor.
  /// @param position Bins of the direction in which it lies.
  /// @param direction Bins of its direction.
  /// @param weight Weight of the neighbor.
  /// @param histogram The histogram to add to.
  void add(int ring,
           const SoftBin& position,
           const SoftBin& direction,
           double weight,
           std::vector<double>& histogram) const {
    const auto index = [this, ring](int p, int d) {
      const int bin = (ring * options_.position_bins + p) * options_.direction_bins + d;
      return static_cast<std::size_t>(bin);
    };
    const double upper = weight * position.fraction, lower = weight - upper;
    histogram[index(position.lower, direction.lower)] += lower * (1 - direction.fraction);
    histogram[index(position.lower, direction.upper)] += lower * direction.fraction;
    histogram[index(position.upper, direction.lower)] += upper * (1 - direction.fraction);
    histogram[index(position.upper, direction.upper)] += upper * direction.fraction;
  }

  /// @brief Take the square root of a histogram and scale it to unit length.
  /// @param histogram The histogram, without negative values.
  /// @param row The descriptor to write, left as it is for an empty histogram.
  static void normalize(const std::vector<double>& histogram, std::span<float> row) {
    double sum = 0;
    for (const double value : histogram) sum += value;
    if (!(sum > 0)) return;
    // The squared length of the element-wise square root is the sum.
    for (std::size_t i = 0; i != histogram.size(); ++i) row[i] = static_cast<float>(std::sqrt(histogram[i] / sum));
  }

  /// @brief The settings.
  LineGraphDescriptorOptions<FT> options_{};
};

}  // namespace lsfm
