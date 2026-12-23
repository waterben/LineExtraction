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
#include <memory>
#include <numeric>
#include <utility>
#include <vector>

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

/// Runs a body for stripes of rows, on the threads OpenCV has. The body gets the first row and the one behind the last.
template <class Body>
void for_each_stripe(int rows, const Body& body) {
  constexpr int kRows = 32;
  cv::parallel_for_(cv::Range(0, (rows + kRows - 1) / kRows), [&](const cv::Range& stripes) {
    for (int stripe = stripes.start; stripe < stripes.end; ++stripe) {
      body(stripe * kRows, std::min((stripe + 1) * kRows, rows));
    }
  });
}

/// The edge pixels in row-major order. The rest of the linking names one by its number in this list.
struct EdgeList {
  std::vector<ChainPoint> points{};
  std::vector<int> row_begin{};      // the number of the first edge pixel of each row, and of all behind the last row
  std::unique_ptr<int[]> numbers{};  // the number at every edge pixel's row-major index; unset for other pixels
};

EdgeList list_edges(const EdgeView& view) {
  EdgeList edges;
  edges.row_begin.assign(at(view.rows) + 1, 0);
  for_each_stripe(view.rows, [&](int begin, int end) {
    for (int y = begin; y < end; ++y) {
      const signed char* const row = view.direction_map + y * view.direction_step;
      edges.row_begin[at(y) + 1] =
          static_cast<int>(std::count_if(row, row + view.cols, [](signed char direction) { return direction >= 0; }));
    }
  });
  std::partial_sum(edges.row_begin.begin(), edges.row_begin.end(), edges.row_begin.begin());

  edges.points.resize(at(edges.row_begin.back()));
  edges.numbers = std::make_unique_for_overwrite<int[]>(at(view.rows) * at(view.cols));
  for_each_stripe(view.rows, [&](int begin, int end) {
    for (int y = begin; y < end; ++y) {
      const signed char* const row = view.direction_map + y * view.direction_step;
      int* const numbers = edges.numbers.get() + at(y) * at(view.cols);
      int number = edges.row_begin[at(y)];
      for (int x = 0; x < view.cols; ++x) {
        if (row[x] < 0) continue;
        numbers[x] = number;
        edges.points[at(number++)] = ChainPoint{static_cast<short>(x), static_cast<short>(y)};
      }
    }
  });
  return edges;
}

/// The links of the edge pixels, by number; -1 stands for none.
struct Links {
  std::vector<int> successors{};
  std::vector<int> previous{};

  /// The pixel behind one in its chain: the successor, if that keeps the pixel.
  [[nodiscard]] int next(int edge) const {
    const int successor = successors[at(edge)];
    return successor >= 0 && previous[at(successor)] == edge ? successor : -1;
  }
};

/// Links the last pixel of a chain to the first one of another chain behind a gap.
void link_over_gaps(
    const EdgeView& view, const EdgeList& edges, const std::vector<unsigned char>& claimed, int max_gap, Links& links) {
  const FirstOfChain is_first{edges.numbers.get(), claimed.data()};
  std::vector<GapTarget> targets(edges.points.size());
  for_each_stripe(view.rows, [&](int begin, int end) {
    for (int edge = edges.row_begin[at(begin)]; edge < edges.row_begin[at(end)]; ++edge) {
      if (links.successors[at(edge)] >= 0) continue;
      const ChainPoint& point = edges.points[at(edge)];
      targets[at(edge)] = gap_target(view, point.x, point.y, max_gap, is_first);
    }
  });
  for (int edge = 0; edge < static_cast<int>(targets.size()); ++edge) {
    const GapTarget& target = targets[at(edge)];
    if (target.index < 0) continue;
    const int successor = edges.numbers[at(target.index)];
    links.successors[at(edge)] = successor;
    int& kept = links.previous[at(successor)];
    if (kept < 0 || gap_key(target, edge) > gap_key(targets[at(kept)], kept)) kept = edge;
  }
}

/// Links the edge pixels: each claims its successor, and of its claimants each keeps the preferred one.
Links link_edges(const EdgeView& view, const EdgeList& edges, int max_gap) {
  const std::size_t count = edges.points.size();
  Links links{std::vector<int>(count, -1), std::vector<int>(count, -1)};
  for_each_stripe(view.rows, [&](int begin, int end) {
    for (int edge = edges.row_begin[at(begin)]; edge < edges.row_begin[at(end)]; ++edge) {
      const ChainPoint& point = edges.points[at(edge)];
      const int successor = successor_of(view, point.x, point.y);
      if (successor >= 0) links.successors[at(edge)] = edges.numbers[at(successor)];
    }
  });

  // A stripe takes the claims on its own pixels, some of which come from the row before or behind it, so no two
  // stripes write to the same pixel.
  const auto for_each_claim = [&](int begin, int end, const auto& take) {
    const int first = edges.row_begin[at(begin)];
    const int last = edges.row_begin[at(end)];
    const int claimants_end = edges.row_begin[at(std::min(end + 1, view.rows))];
    for (int edge = edges.row_begin[at(std::max(begin - 1, 0))]; edge < claimants_end; ++edge) {
      const int successor = links.successors[at(edge)];
      if (successor >= first && successor < last) take(edge, successor);
    }
  };
  std::vector<unsigned char> claimed(count, 0);
  for_each_stripe(view.rows, [&](int begin, int end) {
    for_each_claim(begin, end, [&](int, int successor) { claimed[at(successor)] = 1; });
  });

  const auto key = [&](int edge, int successor) {
    return key_of_claim(view, edges.points[at(edge)], edges.points[at(successor)], claimed[at(edge)] != 0, edge);
  };
  for_each_stripe(view.rows, [&](int begin, int end) {
    for_each_claim(begin, end, [&](int edge, int successor) {
      int& kept = links.previous[at(successor)];
      if (kept < 0 || key(edge, successor) > key(kept, successor)) kept = edge;
    });
  });
  if (max_gap > 0) link_over_gaps(view, edges, claimed, max_gap, links);
  return links;
}

/// Appends chains and their points to others.
void append(const LineChains& from, std::size_t first_chain, std::size_t last_chain, LineChains& to) {
  if (first_chain == last_chain) return;
  const int begin = from.chains[first_chain].begin;
  const int shift = static_cast<int>(to.points.size()) - begin;
  to.points.insert(to.points.end(), from.points.begin() + begin, from.points.begin() + from.chains[last_chain - 1].end);
  for (std::size_t chain = first_chain; chain < last_chain; ++chain) {
    to.chains.push_back(PointRange{from.chains[chain].begin + shift, from.chains[chain].end + shift});
  }
}

/// Puts two lists of chains, each by ascending head, into one.
LineChains merge(const LineChains& a, const LineChains& b) {
  const auto head_of = [](const LineChains& chains, std::size_t chain) {
    const ChainPoint& head = chains.points[at(chains.chains[chain].begin)];
    return std::pair(head.y, head.x);
  };
  LineChains merged;
  std::size_t from_a = 0;
  for (std::size_t from_b = 0; from_b < b.chains.size(); ++from_b) {
    std::size_t end = from_a;
    while (end < a.chains.size() && head_of(a, end) < head_of(b, from_b)) ++end;
    append(a, from_a, end, merged);
    append(b, from_b, from_b + 1, merged);
    from_a = end;
  }
  append(a, from_a, a.chains.size(), merged);
  return merged;
}

/// Hands the settings to an edge source.
void configure(Edges& source, const ChainSettings& settings) {
  // The device form has been compared with this one up to 5 taps only.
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

void check_max_gap(int max_gap) { CV_Assert(max_gap >= 0 && max_gap <= kLargestSide); }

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
  edges.gradient = ChainGradient{source.gx(), source.gy()};
  return edges;
}

void link_chains(const ChainEdges& edges, int min_pixels, int max_gap, LineChains& out) {
  check_max_gap(max_gap);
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
  const EdgeList list = list_edges(view);
  const Links links = link_edges(view, list, max_gap);

  std::vector<unsigned char> reached(list.points.size(), 0);
  // Appends the chain from a head up to its last pixel, or back to the head on a cycle.
  const auto follow = [&](int head, LineChains& chains) {
    const int begin = static_cast<int>(chains.points.size());
    int max_magnitude = 0;
    for (int edge = head; edge >= 0 && reached[at(edge)] == 0; edge = links.next(edge)) {
      reached[at(edge)] = 1;
      const ChainPoint& point = list.points[at(edge)];
      max_magnitude = std::max(max_magnitude, view.magnitude(point.x, point.y));
      chains.points.push_back(point);
    }
    remove_corners(chains.points, at(begin));
    const int end = static_cast<int>(chains.points.size());
    if (is_kept_chain(end - begin, max_magnitude, min_pixels, edges.high)) {
      chains.chains.push_back(PointRange{begin, end});
    } else {
      chains.points.resize(at(begin));
    }
  };

  // No two chains share a pixel, so the stripes follow the chains whose heads they hold independently.
  std::vector<LineChains> found(at(view.rows));
  for_each_stripe(view.rows, [&](int begin, int end) {
    for (int edge = list.row_begin[at(begin)]; edge < list.row_begin[at(end)]; ++edge) {
      if (links.previous[at(edge)] < 0) follow(edge, found[at(begin)]);
    }
  });
  for (const LineChains& chains : found) append(chains, 0, chains.chains.size(), out);

  // What no head reaches lies on a cycle, which is cut before the first of its pixels.
  LineChains cycles;
  for (int edge = 0; edge < static_cast<int>(list.points.size()); ++edge) {
    if (reached[at(edge)] == 0) follow(edge, cycles);
  }
  // The order of the chains is that of their heads, whichever kind they are.
  if (!cycles.chains.empty()) out = merge(out, cycles);
}

std::vector<PointRange> cut_chains(const std::vector<ChainPoint>& points, const std::vector<PointRange>& chains) {
  std::vector<int> marks(points.size(), kInside);
  for (const PointRange& chain : chains) {
    marks[at(chain.begin)] = kChainBegin;
    for (int point = chain.begin; point < chain.end; ++point) {
      const int cut = corner_cut(points.data(), chain.begin, chain.end, point);
      if (cut >= 0) marks[at(cut)] = kCorner;
    }
  }
  std::vector<PointRange> pieces;
  for (const PointRange& chain : chains) {
    for (int point = chain.begin; point < chain.end; ++point) {
      if (begins_piece(marks.data(), point)) pieces.push_back(PointRange{point, point});
      ++pieces.back().end;
    }
  }
  return pieces;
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

LineChains detect_line_chains(const cv::Mat& image, const ChainSettings& settings, ChainGradient* gradient) {
  LineChains out;
  const ChainEdges edges = find_edges(image, settings);
  link_chains(edges, settings.min_pixels, settings.max_gap, out);
  if (gradient != nullptr) *gradient = edges.gradient;
  const std::vector<PointRange> pieces = settings.corner_rule ? cut_chains(out.points, out.chains) : out.chains;
  out.segments = fit_ranges(out.points, split_chains(out.points, pieces, settings));
  return out;
}

}  // namespace detail
}  // namespace lsfm
