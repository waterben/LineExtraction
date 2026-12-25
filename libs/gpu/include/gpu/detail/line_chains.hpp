//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_chains.hpp
/// @brief The line chains of `LsdChains`: edge pixels linked by local rules, split and fitted, on the CPU.

#pragma once

#include <geometry/line.hpp>
#include <gpu/detail/chain_types.hpp>
#include <opencv2/core.hpp>

#include <cstddef>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief The settings of the detector, with the meaning and the defaults of `LsdCC`'s.
struct ChainSettings {
  float low = 0.004F;          ///< @brief A pixel can be an edge where its relative magnitude is above this
  float high = 0.012F;         ///< @brief A chain is kept when one of its pixels is above this relative magnitude
  int min_pixels = 10;         ///< @brief The fewest pixels of a chain and of a segment, above 1
  float error_distance = 2.F;  ///< @brief The distance in pixels above which a range is split, above 0
  int kernel_size = 3;         ///< @brief The taps of the Sobel kernel, 3, 5 or 7
  int max_gap = 0;             ///< @brief The most missing pixels over which two chains are joined, 0 to 32767
  bool corner_rule = false;    ///< @brief Whether chains are cut where they turn sharply, as with `CC_CORNER_RULE`
};

/// @brief Whether both forms of the detector have the same derivatives with a Sobel kernel.
///
/// From 9 taps on the scaled weights have fractions with which a response can lie halfway between two whole numbers,
/// and a device can round it to the other one than the CPU.
/// @param taps The taps of the kernel.
/// @return True for 3, 5 and 7.
[[nodiscard]] constexpr bool is_chain_kernel(int taps) { return taps == 3 || taps == 5 || taps == 7; }

/// @brief What the detector finds in an image.
struct LineChains {
  std::vector<ChainPoint> points{};     ///< @brief The pixels that stay in the chains, chain after chain, head first
  std::vector<PointRange> chains{};     ///< @brief The range of every chain, by ascending head in row-major order
  std::vector<FittedRange> segments{};  ///< @brief The segments, in chain order and then by ascending begin
};

/// @brief The gradient a detection computed for its image.
struct ChainGradient {
  cv::Mat dx{};  ///< @brief `CV_16S`, the Sobel derivative in x; empty for an image of fewer than three rows or columns
  cv::Mat dy{};  ///< @brief `CV_16S`, the Sobel derivative in y, with the size of `dx`
};

/// @brief The edges of an image, as the linking reads them.
struct ChainEdges {
  cv::Mat direction_map{};   ///< @brief `CV_8S`, the direction of an edge pixel as `FastNMS8` numbers it, else -1
  cv::Mat magnitude{};       ///< @brief `CV_32S`, the squared gradient magnitude
  int high = 0;              ///< @brief A chain needs a pixel whose magnitude is above this
  ChainGradient gradient{};  ///< @brief The gradient they were found in
};

/// @brief Find the edge pixels of an image with the Sobel gradient and the suppression `LsdCC` uses, on the CPU.
///
/// An image with fewer than three rows or columns has no edge pixel.
/// @param image A non-empty `CV_8UC1` image with at most 32767 rows and columns.
/// @param settings The relative thresholds.
/// @return The direction map, the magnitude and the absolute upper threshold.
/// @throws cv::Exception For another image or a kernel size other than 3, 5 and 7.
[[nodiscard]] ChainEdges find_edges(const cv::Mat& image, const ChainSettings& settings);

/// @brief Link edge pixels into ordered chains, each link by a rule that reads a fixed neighborhood.
///
/// Every edge pixel picks at most one successor and keeps at most one predecessor, so the links form paths and
/// cycles. With a gap search, the last pixel of a chain that found no successor then looks for the first pixel of
/// another chain up to `max_gap` pixels further on in its direction, so that both become one chain. A cycle is cut
/// before its first pixel in row-major order. Where a chain turns at right angles from pixel to pixel, as along a
/// diagonal edge two pixels wide, every second of those corners is then removed. A chain is dropped when fewer than
/// `min_pixels` pixels stay, or when none of its pixels, removed ones included, exceeds `high`. The work is spread over
/// OpenCV's threads (`cv::setNumThreads`); the result does not depend on their number.
/// @param edges The edges, with a direction map and a magnitude of the same size.
/// @param min_pixels The fewest pixels of a kept chain.
/// @param max_gap The most missing pixels over which two chains are joined; 0 for no gap search.
/// @param out Receives the points and the chains; its segments are cleared.
/// @throws cv::Exception For maps of other types or sizes, and for a gap outside 0 to 32767.
void link_chains(const ChainEdges& edges, int min_pixels, int max_gap, LineChains& out);

/// @brief Cut chains where they turn sharply, by the corner rule of `LsdCC`.
/// @param points The points of all chains.
/// @param chains The range of every chain.
/// @return The pieces, in chain order and then by ascending begin; together they cover every point of a chain once.
[[nodiscard]] std::vector<PointRange> cut_chains(const std::vector<ChainPoint>& points,
                                                 const std::vector<PointRange>& chains);

/// @brief Split chains into straight ranges as `LsdCC` does.
/// @param points The points of all chains.
/// @param chains The range of every chain, or of every piece `cut_chains` makes of them.
/// @param settings The fewest pixels of a range and the error distance.
/// @return The ranges, in chain order and then by ascending begin; neighbors may share a point.
/// @throws cv::Exception When `min_pixels` is below 2 or `error_distance` is not above 0.
[[nodiscard]] std::vector<PointRange> split_chains(const std::vector<ChainPoint>& points,
                                                   const std::vector<PointRange>& chains,
                                                   const ChainSettings& settings);

/// @brief Fit a line to each range by total least squares.
/// @param points The points the ranges index.
/// @param ranges The ranges, none of them empty.
/// @return One fitted line per range.
[[nodiscard]] std::vector<FittedRange> fit_ranges(const std::vector<ChainPoint>& points,
                                                  const std::vector<PointRange>& ranges);

/// @brief Find the edges of an image, link them, split the chains and fit the segments.
/// @param image A non-empty `CV_8UC1` image with at most 32767 rows and columns.
/// @param settings The settings.
/// @param[out] gradient Receives the gradient the edges were found in, unless it is null.
/// @return The points, the chains and the segments.
/// @throws cv::Exception For another image, a kernel size other than 3, 5 and 7, or settings `split_chains` or
/// `link_chains` refuses.
[[nodiscard]] LineChains detect_line_chains(const cv::Mat& image,
                                            const ChainSettings& settings,
                                            ChainGradient* gradient = nullptr);

/// @brief The segments as the line segments the detectors of `lib_lsd` give.
/// @tparam FT The floating-point type of the line segments.
/// @param chains Points and fitted segments.
/// @return One line segment per fitted range, between the first and the last point of the range.
template <class FT>
[[nodiscard]] std::vector<LineSegment<FT>> to_line_segments(const LineChains& chains) {
  std::vector<LineSegment<FT>> segments;
  segments.reserve(chains.segments.size());
  for (const FittedRange& fitted : chains.segments) {
    const ChainPoint& first = chains.points[static_cast<std::size_t>(fitted.range.begin)];
    const ChainPoint& last = chains.points[static_cast<std::size_t>(fitted.range.end - 1)];
    const Line<FT> line(static_cast<FT>(fitted.nx), static_cast<FT>(fitted.ny), static_cast<FT>(fitted.cx),
                        static_cast<FT>(fitted.cy));
    segments.emplace_back(line, cv::Point(first.x, first.y), cv::Point(last.x, last.y));
  }
  return segments;
}

}  // namespace detail
}  // namespace lsfm
