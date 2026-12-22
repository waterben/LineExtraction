//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "chain_edges.hpp"
#include "line_rules.hpp"
#include <edge/edge_source.hpp>
#include <gpu/detail/line_chains.hpp>
#include <imgproc/derivative_gradient.hpp>

#include <algorithm>
#include <cstddef>
#include <limits>
#include <utility>

namespace lsfm {
namespace detail {

namespace {

// The edge source LsdCC's gradient and suppression correspond to.
using Edges = EdgeSourceGRAD<DerivativeGradient<uchar, short, int, float, SobelDerivative, QuadraticMagnitude>,
                             NonMaximaSuppression<short, int, float, FastNMS8<short, int, float>>>;

constexpr int kLargestSide = std::numeric_limits<short>::max();

std::size_t at(int index) { return static_cast<std::size_t>(index); }

/// Removes the surplus corners of the chain that takes the points from `begin` to the last one.
void remove_corners(std::vector<ChainPoint>& points, std::size_t begin) {
  if (points.size() - begin < 3) return;
  std::size_t kept = begin + 1;
  std::size_t last_other = begin;
  // The rules read the linked chain, while the points that stay are written over its start.
  ChainPoint before = points[begin];
  for (std::size_t i = begin + 1; i < points.size(); ++i) {
    const ChainPoint point = points[i];
    const bool corner = i + 1 < points.size() && is_corner(before, point, points[i + 1]);
    if (!corner) last_other = i;
    before = point;
    if (corner && !keeps_corner(static_cast<int>(i), static_cast<int>(last_other))) continue;
    points[kept++] = point;
  }
  points.resize(kept);
}

/// Hands the settings to an edge source.
void configure(Edges& source, const ChainSettings& settings) {
  // A larger Sobel kernel overflows the products of the suppression.
  CV_Assert(settings.kernel_size == 3 || settings.kernel_size == 5);
  source.pixelExtractor().threshold(static_cast<double>(settings.low), static_cast<double>(settings.high));
  source.pixelExtractor().border(1);
  source.value("grad_kernel_size", settings.kernel_size);
}

ChainEdgeSetup setup_of(const Edges& source) {
  const auto& gradient = source.responseFilter();
  const auto& suppression = source.pixelExtractor();
  ChainEdgeSetup setup;
  setup.derivative = gradient.derivative().derivativeKernel();
  setup.smoothing = gradient.derivative().smoothingKernel();
  // As NonMaximaSuppression::process turns its relative thresholds into absolute ones.
  setup.low = std::max(gradient.magnitudeThreshold(suppression.thresholdLow()), 0);
  setup.high = std::max(gradient.magnitudeThreshold(suppression.thresholdHigh()), 0);
  if (setup.low > setup.high) std::swap(setup.low, setup.high);
  return setup;
}

}  // namespace

ChainEdgeSetup chain_edge_setup(const ChainSettings& settings) {
  Edges source;
  configure(source, settings);
  return setup_of(source);
}

void check_chain_image(const cv::Mat& image) {
  CV_Assert(!image.empty() && image.type() == CV_8UC1);
  CV_Assert(image.rows <= kLargestSide && image.cols <= kLargestSide);
}

void check_split_settings(const ChainSettings& settings) {
  CV_Assert(settings.min_pixels > 1 && settings.error_distance > 0.F);
}

ChainEdges find_edges(const cv::Mat& image, const ChainSettings& settings) {
  check_chain_image(image);
  Edges source;
  configure(source, settings);

  ChainEdges edges;
  edges.high = setup_of(source).high;
  if (is_all_frame(image)) {
    edges.direction_map = cv::Mat(image.size(), CV_8SC1, cv::Scalar(-1));
    edges.magnitude = cv::Mat::zeros(image.size(), CV_32SC1);
    return edges;
  }
  source.process(image);
  edges.direction_map = source.directionMap();
  edges.magnitude = source.magnitude();
  return edges;
}

void link_chains(const ChainEdges& edges, int min_pixels, LineChains& out) {
  out.points.clear();
  out.chains.clear();
  out.segments.clear();
  if (edges.direction_map.empty()) return;
  CV_Assert(edges.direction_map.type() == CV_8SC1 && edges.magnitude.type() == CV_32SC1);
  CV_Assert(edges.direction_map.size() == edges.magnitude.size());
  CV_Assert(edges.direction_map.rows <= kLargestSide && edges.direction_map.cols <= kLargestSide);

  EdgeView view;
  view.direction_map = edges.direction_map.ptr<signed char>();
  view.direction_step = static_cast<long long>(edges.direction_map.step1());
  view.magnitude_map = edges.magnitude.ptr<int>();
  view.magnitude_step = static_cast<long long>(edges.magnitude.step1());
  view.rows = edges.direction_map.rows;
  view.cols = edges.direction_map.cols;
  const int size = view.rows * view.cols;

  std::vector<int> successors(at(size), -1);
  for (int y = 0; y < view.rows; ++y) {
    for (int x = 0; x < view.cols; ++x) successors[at(y * view.cols + x)] = successor_of(view, x, y);
  }

  // The links that both ends keep.
  std::vector<int> previous(at(size), -1);
  std::vector<int> next(at(size), -1);
  for (int y = 0; y < view.rows; ++y) {
    for (int x = 0; x < view.cols; ++x) {
      const int index = y * view.cols + x;
      const int kept = predecessor_of(view, successors.data(), x, y);
      previous[at(index)] = kept;
      if (kept >= 0) next[at(kept)] = index;
    }
  }

  // What no walk from a head reaches lies on a cycle, which is cut before the first of its pixels in this order.
  std::vector<bool> reached(at(size), false);
  const auto reach = [&](int head) {
    for (int i = head; i >= 0; i = next[at(i)]) reached[at(i)] = true;
  };
  for (int index = 0; index < size; ++index) {
    if (previous[at(index)] < 0) reach(index);
  }
  for (int index = 0; index < size; ++index) {
    if (reached[at(index)]) continue;
    next[at(previous[at(index)])] = -1;
    previous[at(index)] = -1;
    reach(index);
  }

  for (int head = 0; head < size; ++head) {
    if (previous[at(head)] >= 0 || view.direction(head % view.cols, head / view.cols) < 0) continue;
    const int begin = static_cast<int>(out.points.size());
    int max_magnitude = 0;
    for (int i = head; i >= 0; i = next[at(i)]) {
      const int x = i % view.cols;
      const int y = i / view.cols;
      max_magnitude = std::max(max_magnitude, view.magnitude(x, y));
      out.points.push_back(ChainPoint{static_cast<short>(x), static_cast<short>(y)});
    }
    remove_corners(out.points, at(begin));
    const int end = static_cast<int>(out.points.size());
    if (is_kept_chain(end - begin, max_magnitude, min_pixels, edges.high)) {
      out.chains.push_back(PointRange{begin, end});
    } else {
      out.points.resize(at(begin));
    }
  }
}

std::vector<PointRange> split_chains(const std::vector<ChainPoint>& points,
                                     const std::vector<PointRange>& chains,
                                     const ChainSettings& settings) {
  check_split_settings(settings);
  std::vector<PointRange> ranges;
  // The ranges still to look at, the first one on top, so they come out by ascending begin.
  std::vector<PointRange> open;
  for (const PointRange& chain : chains) {
    open.push_back(chain);
    while (!open.empty()) {
      const PointRange range = open.back();
      open.pop_back();
      const RangeAction action = range_action(range.end - range.begin, settings.min_pixels, settings.error_distance);
      if (action == RangeAction::kDrop) continue;
      Split split;
      if (action == RangeAction::kExamine) {
        const int farthest = first_farthest(points.data(), range.begin, range.end);
        split = split_range(points.data(), range.begin, range.end, farthest, settings.error_distance);
      }
      if (!split.split) {
        ranges.push_back(range);
        continue;
      }
      open.push_back(PointRange{split.right_begin, range.end});
      open.push_back(PointRange{range.begin, split.left_end});
    }
  }
  return ranges;
}

std::vector<FittedRange> fit_ranges(const std::vector<ChainPoint>& points, const std::vector<PointRange>& ranges) {
  std::vector<FittedRange> fitted;
  fitted.reserve(ranges.size());
  for (const PointRange& range : ranges) {
    const ChainPoint& origin = points[at(range.begin)];
    FitSums sums;
    for (int i = range.begin; i < range.end; ++i) {
      add_point(sums, points[at(i)].x - origin.x, points[at(i)].y - origin.y);
    }
    const FittedLine line = line_from_sums(sums, origin.x, origin.y);
    fitted.push_back(FittedRange{range, line.nx, line.ny, line.cx, line.cy});
  }
  return fitted;
}

LineChains detect_line_chains(const cv::Mat& image, const ChainSettings& settings) {
  LineChains out;
  link_chains(find_edges(image, settings), settings.min_pixels, out);
  out.segments = fit_ranges(out.points, split_chains(out.points, out.chains, settings));
  return out;
}

}  // namespace detail
}  // namespace lsfm
