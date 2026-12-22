//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file LineGraphMatcher.hpp
/// @brief Matches the line segments and junctions of two line graphs.

#pragma once

#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lfd/FeatureFilter.hpp>
#include <lfd/LineGraphDescriptor.hpp>
#include <lsd/line_graph.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <span>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace lsfm {

/// @brief Settings of LineGraphMatcher.
///
/// The distance of two segments is the Euclidean distance of their appearance
/// rows plus `context_weight` times that of their graph descriptors.
/// `temperature` and `distance_scale` are in units of this distance, and their
/// defaults fit appearance rows of unit length, such as those of LBD.
/// @tparam FT Floating-point type.
template <class FT>
struct LineGraphMatcherOptions {
  /// @brief Shortest segment that is matched, in pixels; at least 0.
  FT min_length{15};
  /// @brief Number of nearest segments of the other image each segment may be matched to; at least 1.
  int candidates{20};
  /// @brief Number of nearest segments of the same image that may support a match; at least 1.
  int neighbors{25};
  /// @brief Weight of the graph descriptor's distance beside the appearance distance, at most the largest float;
  /// 0 leaves it out.
  FT context_weight{1};
  /// @brief How much a candidate loses for being farther than the best one of either segment; above 0.
  FT temperature{static_cast<FT>(0.2)};
  /// @brief Scale over which a large distance lowers a candidate; above 0.
  FT distance_scale{static_cast<FT>(0.5)};
  /// @brief Tolerated difference between the turns of a segment and of its neighbor, in degrees; above 0.
  FT angle_std{15};
  /// @brief Tolerated difference of a neighbor's offset, as a fraction of its distance; above 0.
  FT offset_std{static_cast<FT>(0.35)};
  /// @brief Added to a neighbor's distance, so that near neighbors are not judged too strictly, in pixels; above 0.
  FT offset_slack{5};
  /// @brief Support every candidate has without any neighbor; at least 0.
  FT isolated_support{static_cast<FT>(0.05)};
  /// @brief Number of rounds in which the neighbors' matches are taken into account; at least 1.
  int iterations{5};
  /// @brief Least number of matched segments two matched junctions share; at least 1.
  int min_common{2};
  /// @brief Settings of the graph descriptor.
  LineGraphDescriptorOptions<FT> context{};
};

/// @brief The segments and junctions two images have in common.
/// @tparam FT Floating-point type.
template <class FT>
struct LineGraphMatches {
  /// @brief Matched segments, as indices into the two segment vectors, by ascending distance.
  std::vector<DescriptorMatch<FT>> lines{};
  /// @brief Matched junctions, as node indices of the two graphs, by ascending distance.
  std::vector<DescriptorMatch<FT>> nodes{};
};

/// @brief Turn every segment the way its graph edge runs.
///
/// A segment whose edge is reversed is returned with its start and end point
/// swapped, the others as they are. A descriptor that depends on the direction
/// of a segment, such as LBD, is then computed the same way in two images.
/// Use the result to compute such a descriptor only. LineGraphMatcher takes
/// the segments the graph was built from, as the graph turns them itself.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the segments.
/// @param segments The segments.
/// @param graph The graph of these segments, edge `i` belonging to segment `i`.
/// @return The directed segments, in the same order.
/// @throws std::invalid_argument When the graph does not have one edge per segment.
template <class FT, template <class> class LPT>
std::vector<LineSegment<FT, LPT>> directedSegments(const std::vector<LineSegment<FT, LPT>>& segments,
                                                   const LineGraph<FT>& graph) {
  if (graph.edges().size() != segments.size())
    throw std::invalid_argument("line graph: " + std::to_string(segments.size()) + " segments, but " +
                                std::to_string(graph.edges().size()) + " edges");
  std::vector<LineSegment<FT, LPT>> ret(segments);
  // Flipping the normal turns the segment around without any rounding.
  for (std::size_t i = 0; i != ret.size(); ++i)
    if (graph.edges()[i].reversed) ret[i].normalFlip();
  return ret;
}

/// @brief Matches the segments of two line graphs by their appearance and their neighbors.
///
/// Segments often look alike, such as the edges of a facade. Each segment of
/// the first image therefore keeps several candidates, the segments of the
/// second image nearest in distance, and the candidates are then judged by
/// their surroundings, as in relaxation labeling: a candidate gains support
/// from every neighbor that has a candidate of its own fitting the same turn
/// and the same offset. Support counts more the surer the neighbor's candidate
/// is, and after each round the scores are scaled so that the candidates of one
/// segment, of either image, compete with each other. A match is a pair that
/// is each other's best.
///
/// Two junctions are matched when at least `min_common` of their segments are
/// matched to each other. Only validated junctions that are neither endpoints
/// nor bends take part, and every junction has at most one partner.
///
/// The segments of an image are compared with their neighbors in the same
/// image, so the two images must show the scene at a similar scale and from a
/// moderately different view. They may be turned and moved freely.
///
/// For `n` segments per image, the cost grows with `n * n` for the distances
/// and the neighbors, and with `n * neighbors * candidates * candidates` for
/// the support.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the segments.
template <class FT, template <class> class LPT = Vec2>
class LineGraphMatcher {
 public:
  /// @brief Segment type.
  typedef LineSegment<FT, LPT> Segment;
  /// @brief Vector of segments.
  typedef std::vector<Segment> SegmentVector;

  /// @brief Create a matcher.
  /// @param options The settings.
  /// @throws std::invalid_argument When a setting is outside its range.
  explicit LineGraphMatcher(const LineGraphMatcherOptions<FT>& options = LineGraphMatcherOptions<FT>())
      : options_(options), descriptor_(options.context) {
    const auto positive = [](FT value) { return std::isfinite(value) && value > 0; };
    const auto not_negative = [](FT value) { return std::isfinite(value) && value >= 0; };
    if (!not_negative(options.min_length) || !not_negative(options.context_weight) ||
        !not_negative(options.isolated_support))
      throw std::invalid_argument(
          "line graph matcher: min_length, context_weight and isolated_support must be finite and >= 0");
    // The distances are summed in single precision.
    if (static_cast<double>(options.context_weight) > static_cast<double>(std::numeric_limits<float>::max()))
      throw std::invalid_argument("line graph matcher: context_weight is too large");
    if (!positive(options.temperature) || !positive(options.distance_scale) || !positive(options.angle_std) ||
        !positive(options.offset_std) || !positive(options.offset_slack))
      throw std::invalid_argument(
          "line graph matcher: temperature, distance_scale, angle_std, offset_std and offset_slack must be finite "
          "and > 0");
    if (options.candidates < 1 || options.neighbors < 1 || options.iterations < 1 || options.min_common < 1)
      throw std::invalid_argument("line graph matcher: candidates, neighbors, iterations and min_common must be >= 1");
  }

  /// @brief Get the settings.
  /// @return The settings.
  const LineGraphMatcherOptions<FT>& options() const { return options_; }

  /// @brief Match the segments and junctions of two images.
  ///
  /// The appearance matrices hold one row per segment, such as LBD descriptors
  /// of the segments directedSegments() returns, compared by their Euclidean
  /// distance. Any depth OpenCV converts to CV_32F works. With an empty matrix
  /// for both images, segments are compared by their graph descriptors only.
  ///
  /// A segment shorter than `min_length`, with a coordinate that is not finite
  /// or with an appearance row that is not finite is never matched. The
  /// distance of a line match is `-ln(s / (isolated_support + neighbors))` for
  /// its score `s`, so smaller is better and it is never negative. The distance
  /// of a junction match is the mean of the distances of the line matches the
  /// two junctions share.
  /// @param segments_a Segments of the first image.
  /// @param graph_a Graph of these segments, edge `i` belonging to segment `i`.
  /// @param appearance_a One row per segment of the first image, or empty.
  /// @param segments_b Segments of the second image.
  /// @param graph_b Graph of these segments.
  /// @param appearance_b One row per segment of the second image, or empty.
  /// @return The matches.
  /// @throws std::invalid_argument When a graph does not belong to its segments, an appearance matrix does not have
  ///   one row per segment or has several channels, the two matrices have different numbers of columns, or only one
  ///   image with segments has a matrix.
  LineGraphMatches<FT> match(const SegmentVector& segments_a,
                             const LineGraph<FT>& graph_a,
                             const cv::Mat& appearance_a,
                             const SegmentVector& segments_b,
                             const LineGraph<FT>& graph_b,
                             const cv::Mat& appearance_b) const {
    checkAppearance(appearance_a, segments_a.size());
    checkAppearance(appearance_b, segments_b.size());
    if (!appearance_a.empty() && !appearance_b.empty() && appearance_a.cols != appearance_b.cols)
      throw std::invalid_argument("line graph matcher: the appearance matrices have " +
                                  std::to_string(appearance_a.cols) + " and " + std::to_string(appearance_b.cols) +
                                  " columns");
    if (appearance_a.empty() != appearance_b.empty() && !segments_a.empty() && !segments_b.empty())
      throw std::invalid_argument("line graph matcher: only one image has an appearance matrix");

    const View a = view(segments_a, graph_a, appearance_a);
    const View b = view(segments_b, graph_b, appearance_b);
    LineGraphMatches<FT> ret;
    if (a.index.empty() || b.index.empty()) return ret;
    const Candidates candidates = select(distances(a, b));
    ret.lines = mutualBest(relax(candidates, link(a, b, candidates)), candidates, a, b);
    ret.nodes = matchNodes(graph_a, graph_b, ret.lines);
    return ret;
  }

 private:
  /// @brief Smallest compatibility of two candidates that is kept.
  static constexpr double kMinCompatibility = 1e-3;
  /// @brief Added to the sum of the scores a score is divided by.
  static constexpr double kNormFloor = 1e-3;
  /// @brief No slot or node.
  static constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

  /// @brief The segments of one image that can be matched.
  struct View {
    /// @brief Index of each usable segment in the image's segments.
    std::vector<std::size_t> index{};
    /// @brief Directed geometry of each usable segment.
    std::vector<detail::OrientedSegment> frames{};
    /// @brief CV_32F appearance row of each usable segment; empty without appearance.
    cv::Mat appearance{};
    /// @brief CV_32F graph descriptor of each usable segment; empty when it has no weight.
    cv::Mat context{};
  };

  /// @brief The candidates of all usable segments of the first image, `per_row` slots for each.
  struct Candidates {
    /// @brief Number of usable segments of the first image.
    std::size_t rows{0};
    /// @brief Number of usable segments of the second image.
    std::size_t cols{0};
    /// @brief Number of candidates of each segment of the first image.
    std::size_t per_row{0};
    /// @brief Segment of the second image of each slot.
    std::vector<std::size_t> column{};
    /// @brief Score of each slot from the distances alone.
    std::vector<double> base{};
  };

  /// @brief The support one candidate can give to another.
  struct Link {
    /// @brief Slot of the supporting candidate.
    std::uint32_t slot{0};
    /// @brief How well the two candidates fit, from kMinCompatibility to 1.
    float compatibility{0};
  };

  /// @brief The links of all slots, grouped by slot and then by neighbor.
  struct Links {
    /// @brief All links.
    std::vector<Link> links{};
    /// @brief End of each neighbor's group in `links`.
    std::vector<std::size_t> group_end{};
    /// @brief End of each slot's groups in `group_end`.
    std::vector<std::size_t> slot_end{};
  };

  /// @brief The best junction of the other image found for a junction.
  struct Partner {
    /// @brief Node of the other graph, kNone when there is none.
    std::size_t node{kNone};
    /// @brief Number of matched segments the two junctions share.
    int common{0};
    /// @brief Mean distance of these line matches.
    double distance{0};
  };

  /// @brief Check the shape of an appearance matrix.
  /// @param appearance The matrix, which may be empty.
  /// @param segments Number of segments of its image.
  static void checkAppearance(const cv::Mat& appearance, std::size_t segments) {
    if (appearance.empty()) return;
    if (appearance.dims != 2 || appearance.channels() != 1)
      throw std::invalid_argument("line graph matcher: an appearance matrix must have two dimensions and one channel");
    if (static_cast<std::size_t>(appearance.rows) != segments)
      throw std::invalid_argument("line graph matcher: " + std::to_string(segments) + " segments, but " +
                                  std::to_string(appearance.rows) + " appearance rows");
  }

  /// @brief Copy some rows of a CV_32F matrix.
  /// @param rows The matrix.
  /// @param index The rows to copy.
  /// @return The copied rows, in the order of `index`.
  static cv::Mat pickRows(const cv::Mat& rows, const std::vector<std::size_t>& index) {
    cv::Mat ret(static_cast<int>(index.size()), rows.cols, CV_32F);
    for (std::size_t i = 0; i != index.size(); ++i)
      rows.row(static_cast<int>(index[i])).copyTo(ret.row(static_cast<int>(i)));
    return ret;
  }

  /// @brief Collect what is known of the segments of one image that can be matched.
  /// @param segments The segments.
  /// @param graph Their graph.
  /// @param appearance Their appearance rows, or empty.
  /// @return The usable segments.
  View view(const SegmentVector& segments, const LineGraph<FT>& graph, const cv::Mat& appearance) const {
    const std::vector<detail::OrientedSegment> oriented = detail::orientSegments(segments, graph);
    for (const LineIncidence<FT>& incidence : graph.incidences())
      if (incidence.line >= segments.size())
        throw std::invalid_argument("line graph matcher: a node names a segment that does not exist");
    cv::Mat rows;
    if (!appearance.empty()) appearance.convertTo(rows, CV_32F);

    View ret;
    const double min_length = static_cast<double>(options_.min_length);
    for (std::size_t i = 0; i != oriented.size(); ++i) {
      if (!(oriented[i].length > 0 && oriented[i].length >= min_length)) continue;
      if (!rows.empty() && !cv::checkRange(rows.row(static_cast<int>(i)))) continue;
      ret.index.push_back(i);
      ret.frames.push_back(oriented[i]);
    }
    if (!rows.empty()) ret.appearance = pickRows(rows, ret.index);
    // All segments describe their surroundings, also those that are not matched.
    if (options_.context_weight > 0) ret.context = pickRows(descriptor_.compute(segments, graph), ret.index);
    return ret;
  }

  /// @brief Add the weighted Euclidean distances of all pairs of rows to a matrix.
  /// @param a Rows of the first image; nothing is added when empty.
  /// @param b Rows of the second image.
  /// @param weight Factor of the distances.
  /// @param sum CV_32F matrix to add to.
  static void addDistances(const cv::Mat& a, const cv::Mat& b, double weight, cv::Mat& sum) {
    if (a.empty() || b.empty()) return;
    cv::Mat distance;
    cv::batchDistance(a, b, distance, CV_32F, cv::noArray(), cv::NORM_L2);
    cv::scaleAdd(distance, weight, sum, sum);
  }

  /// @brief Compute the distances of all pairs of usable segments.
  /// @param a The first image.
  /// @param b The second image.
  /// @return A CV_32F matrix with a row per segment of `a` and a column per segment of `b`.
  cv::Mat distances(const View& a, const View& b) const {
    cv::Mat ret(static_cast<int>(a.index.size()), static_cast<int>(b.index.size()), CV_32F, cv::Scalar(0));
    addDistances(a.appearance, b.appearance, 1, ret);
    addDistances(a.context, b.context, static_cast<double>(options_.context_weight), ret);
    return ret;
  }

  /// @brief Choose the candidates of every segment and score them by their distances.
  /// @param distance The distances of all pairs.
  /// @return The nearest segments of the second image for every segment of the first, ties by the lower index.
  Candidates select(const cv::Mat& distance) const {
    Candidates ret;
    ret.rows = static_cast<std::size_t>(distance.rows);
    ret.cols = static_cast<std::size_t>(distance.cols);
    ret.per_row = std::min(ret.cols, static_cast<std::size_t>(options_.candidates));
    ret.column.reserve(ret.rows * ret.per_row);
    ret.base.reserve(ret.rows * ret.per_row);

    cv::Mat column_min;
    cv::reduce(distance, column_min, 0, cv::REDUCE_MIN);
    const double temperature = static_cast<double>(options_.temperature);
    const double scale = static_cast<double>(options_.distance_scale);
    std::vector<std::size_t> order(ret.cols);
    for (std::size_t i = 0; i != ret.rows; ++i) {
      const std::span<const float> row(distance.ptr<float>(static_cast<int>(i)), ret.cols);
      std::iota(order.begin(), order.end(), std::size_t{0});
      std::partial_sort(
          order.begin(), order.begin() + static_cast<std::ptrdiff_t>(ret.per_row), order.end(),
          [&row](std::size_t l, std::size_t r) { return row[l] < row[r] || (row[l] == row[r] && l < r); });
      const double row_min = row[order.front()];
      for (std::size_t c = 0; c != ret.per_row; ++c) {
        const std::size_t j = order[c];
        const double value = row[j];
        const double excess = (value - row_min) + (value - column_min.at<float>(static_cast<int>(j)));
        ret.column.push_back(j);
        // Rows with huge values can have an infinite distance.
        ret.base.push_back(std::isfinite(value) ? std::exp(-excess / temperature - value / scale) : 0.0);
      }
    }
    return ret;
  }

  /// @brief Find the segments nearest to one segment of the same image.
  /// @param frames All usable segments of the image.
  /// @param target Index of the segment.
  /// @return Up to `neighbors` other segments by the distance of their midpoints, ties by the lower index.
  std::vector<std::size_t> nearest(const std::vector<detail::OrientedSegment>& frames, std::size_t target) const {
    std::vector<std::pair<double, std::size_t>> others;
    others.reserve(frames.size());
    for (std::size_t i = 0; i != frames.size(); ++i)
      if (i != target)
        others.emplace_back(std::hypot(frames[i].x - frames[target].x, frames[i].y - frames[target].y), i);
    const std::size_t count = std::min(others.size(), static_cast<std::size_t>(options_.neighbors));
    std::partial_sort(others.begin(), others.begin() + static_cast<std::ptrdiff_t>(count), others.end());
    std::vector<std::size_t> ret(count);
    for (std::size_t i = 0; i != count; ++i) ret[i] = others[i].second;
    return ret;
  }

  /// @brief Find for every candidate the neighbors' candidates that fit it.
  /// @param a The first image.
  /// @param b The second image.
  /// @param candidates The candidates.
  /// @return The links of all slots.
  Links link(const View& a, const View& b, const Candidates& candidates) const {
    Links ret;
    ret.slot_end.reserve(candidates.column.size());
    for (std::size_t i = 0; i != candidates.rows; ++i) {
      const std::vector<std::size_t> neighbors = nearest(a.frames, i);
      for (std::size_t slot = i * candidates.per_row; slot != (i + 1) * candidates.per_row; ++slot) {
        for (const std::size_t k : neighbors) {
          const std::size_t before = ret.links.size();
          appendLinks(a.frames[i], a.frames[k], b, candidates, candidates.column[slot], k, ret.links);
          if (ret.links.size() != before) ret.group_end.push_back(ret.links.size());
        }
        ret.slot_end.push_back(ret.group_end.size());
      }
    }
    return ret;
  }

  /// @brief Append the candidates of one neighbor that fit one candidate of a segment.
  ///
  /// If segment `p` of the first image is segment `j` of the second, the turn
  /// between them moves the neighbor `n` to a predicted place and direction.
  /// @param p The segment of the first image.
  /// @param n Its neighbor.
  /// @param b The second image.
  /// @param candidates The candidates.
  /// @param j The candidate of `p`.
  /// @param k Index of `n` in the first image.
  /// @param links Where to append.
  void appendLinks(const detail::OrientedSegment& p,
                   const detail::OrientedSegment& n,
                   const View& b,
                   const Candidates& candidates,
                   std::size_t j,
                   std::size_t k,
                   std::vector<Link>& links) const {
    const detail::OrientedSegment& q = b.frames[j];
    const double turn = q.angle - p.angle;
    const double cosine = std::cos(turn), sine = std::sin(turn);
    const double dx = n.x - p.x, dy = n.y - p.y;
    const double offset_x = cosine * dx - sine * dy, offset_y = sine * dx + cosine * dy;
    const double reach = std::hypot(dx, dy);
    const double direction = n.angle + turn;

    const double angle_std = static_cast<double>(options_.angle_std) * std::numbers::pi / 180;
    const double offset_std = static_cast<double>(options_.offset_std);
    const double slack = static_cast<double>(options_.offset_slack);
    // exp(-limit / 2) is the smallest compatibility kept.
    const double limit = -2 * std::log(kMinCompatibility);
    for (std::size_t slot = k * candidates.per_row; slot != (k + 1) * candidates.per_row; ++slot) {
      const std::size_t l = candidates.column[slot];
      if (l == j) continue;
      const detail::OrientedSegment& r = b.frames[l];
      double angle = direction - r.angle;
      angle -= 2 * std::numbers::pi * std::nearbyint(angle / (2 * std::numbers::pi));
      angle /= angle_std;
      if (angle * angle > limit) continue;
      const double rx = r.x - q.x, ry = r.y - q.y;
      // std::hypot guards against overflow, which pixel offsets cannot reach, and is several times slower.
      const double off_x = offset_x - rx, off_y = offset_y - ry;
      const double offset = std::sqrt(off_x * off_x + off_y * off_y) /
                            (0.5 * (reach + std::sqrt(rx * rx + ry * ry)) + slack) / offset_std;
      const double error = angle * angle + offset * offset;
      if (error > limit) continue;
      links.push_back({static_cast<std::uint32_t>(slot), static_cast<float>(std::exp(-error / 2))});
    }
  }

  /// @brief Scale the scores so that the candidates of each segment, of either image, compete.
  /// @param candidates The candidates.
  /// @param scores One score per slot.
  /// @return Each score divided by the larger of the two sums of scores it belongs to.
  static std::vector<double> normalized(const Candidates& candidates, const std::vector<double>& scores) {
    std::vector<double> row(candidates.rows, kNormFloor), column(candidates.cols, kNormFloor);
    for (std::size_t slot = 0; slot != scores.size(); ++slot) {
      row[slot / candidates.per_row] += scores[slot];
      column[candidates.column[slot]] += scores[slot];
    }
    std::vector<double> ret(scores.size());
    for (std::size_t slot = 0; slot != scores.size(); ++slot)
      ret[slot] = scores[slot] / std::max(row[slot / candidates.per_row], column[candidates.column[slot]]);
    return ret;
  }

  /// @brief Score the candidates by the support of their neighbors.
  /// @param candidates The candidates.
  /// @param links Their links.
  /// @return The score of each slot after the last round.
  std::vector<double> relax(const Candidates& candidates, const Links& links) const {
    const double isolated = static_cast<double>(options_.isolated_support);
    std::vector<double> scores = candidates.base;
    std::vector<double> belief = normalized(candidates, scores);
    for (int round = 0; round != options_.iterations; ++round) {
      std::size_t group = 0, i = 0;
      for (std::size_t slot = 0; slot != scores.size(); ++slot) {
        double support = 0;
        // Each neighbor counts once, with its best fitting candidate.
        for (; group != links.slot_end[slot]; ++group) {
          double best = 0;
          for (; i != links.group_end[group]; ++i)
            best = std::max(best, static_cast<double>(links.links[i].compatibility) * belief[links.links[i].slot]);
          support += best;
        }
        scores[slot] = candidates.base[slot] * (isolated + support);
      }
      belief = normalized(candidates, scores);
    }
    return scores;
  }

  /// @brief Keep the pairs that are each other's best.
  /// @param scores The score of each slot.
  /// @param candidates The candidates.
  /// @param a The first image.
  /// @param b The second image.
  /// @return The line matches by ascending distance.
  std::vector<DescriptorMatch<FT>> mutualBest(const std::vector<double>& scores,
                                              const Candidates& candidates,
                                              const View& a,
                                              const View& b) const {
    // Ties go to the lower index of the other image.
    std::vector<std::size_t> of_a(candidates.rows, kNone), of_b(candidates.cols, kNone);
    for (std::size_t slot = 0; slot != scores.size(); ++slot) {
      std::size_t& row = of_a[slot / candidates.per_row];
      if (row == kNone || scores[slot] > scores[row] ||
          (scores[slot] == scores[row] && candidates.column[slot] < candidates.column[row]))
        row = slot;
      // Slots come by ascending segment of the first image.
      std::size_t& column = of_b[candidates.column[slot]];
      if (column == kNone || scores[slot] > scores[column]) column = slot;
    }

    const double most = static_cast<double>(options_.isolated_support) + static_cast<double>(options_.neighbors);
    std::vector<DescriptorMatch<FT>> ret;
    for (std::size_t i = 0; i != candidates.rows; ++i) {
      const std::size_t slot = of_a[i];
      const std::size_t j = candidates.column[slot];
      if (of_b[j] != slot || !(scores[slot] > 0)) continue;
      ret.emplace_back(static_cast<int>(a.index[i]), static_cast<int>(b.index[j]),
                       static_cast<FT>(std::max(0.0, -std::log(scores[slot] / most))));
    }
    std::stable_sort(ret.begin(), ret.end());
    return ret;
  }

  /// @brief Whether a node takes part in the matching of junctions.
  /// @param node The node.
  /// @return True for a validated node that fixes a point.
  static bool isJunction(const LineNode<FT>& node) {
    return node.validated && node.type != LineNodeType::Endpoint && node.type != LineNodeType::Bend;
  }

  /// @brief Get the segments of one node, each once.
  /// @param graph The graph.
  /// @param node Index of the node.
  /// @return The segment indices, ascending.
  static std::vector<std::size_t> segmentsOf(const LineGraph<FT>& graph, std::size_t node) {
    std::vector<std::size_t> ret;
    for (const LineIncidence<FT>& incidence : graph.incidences(node)) ret.push_back(incidence.line);
    std::sort(ret.begin(), ret.end());
    ret.erase(std::unique(ret.begin(), ret.end()), ret.end());
    return ret;
  }

  /// @brief Whether one partner of a junction is better than another.
  /// @param candidate The partner to judge.
  /// @param current The best partner so far.
  /// @return True for more common segments, then a smaller distance, then a lower node index.
  static bool improves(const Partner& candidate, const Partner& current) {
    if (current.node == kNone || candidate.common != current.common) return candidate.common > current.common;
    if (candidate.distance != current.distance) return candidate.distance < current.distance;
    return candidate.node < current.node;
  }

  /// @brief Match the junctions whose segments are matched.
  /// @param a Graph of the first image.
  /// @param b Graph of the second image.
  /// @param lines The line matches.
  /// @return The pairs of junctions that are each other's best, by ascending distance.
  std::vector<DescriptorMatch<FT>> matchNodes(const LineGraph<FT>& a,
                                              const LineGraph<FT>& b,
                                              const std::vector<DescriptorMatch<FT>>& lines) const {
    std::vector<const DescriptorMatch<FT>*> match_of(a.edges().size(), nullptr);
    for (const DescriptorMatch<FT>& line : lines) match_of[static_cast<std::size_t>(line.queryIdx)] = &line;
    std::vector<std::vector<std::size_t>> junctions_of(b.edges().size());
    for (std::size_t node = 0; node != b.nodes().size(); ++node) {
      if (!isJunction(b.nodes()[node])) continue;
      for (const std::size_t line : segmentsOf(b, node)) junctions_of[line].push_back(node);
    }

    std::vector<Partner> of_a(a.nodes().size()), of_b(b.nodes().size());
    for (std::size_t node = 0; node != a.nodes().size(); ++node) {
      if (!isJunction(a.nodes()[node])) continue;
      // Number of common segments and sum of their distances, per node of b.
      std::map<std::size_t, std::pair<int, double>> shared;
      for (const std::size_t line : segmentsOf(a, node)) {
        const DescriptorMatch<FT>* match = match_of[line];
        if (match == nullptr) continue;
        for (const std::size_t other : junctions_of[static_cast<std::size_t>(match->matchIdx)]) {
          auto& [common, sum] = shared[other];
          ++common;
          sum += static_cast<double>(match->distance);
        }
      }
      for (const auto& [other, value] : shared) {
        const auto [common, sum] = value;
        if (common < options_.min_common) continue;
        const double mean = sum / common;
        if (improves({other, common, mean}, of_a[node])) of_a[node] = {other, common, mean};
        if (improves({node, common, mean}, of_b[other])) of_b[other] = {node, common, mean};
      }
    }

    std::vector<DescriptorMatch<FT>> ret;
    for (std::size_t node = 0; node != of_a.size(); ++node) {
      const Partner& partner = of_a[node];
      if (partner.node == kNone || of_b[partner.node].node != node) continue;
      ret.emplace_back(static_cast<int>(node), static_cast<int>(partner.node), static_cast<FT>(partner.distance));
    }
    std::stable_sort(ret.begin(), ret.end());
    return ret;
  }

  /// @brief The settings.
  LineGraphMatcherOptions<FT> options_{};
  /// @brief Describes the surroundings of the segments.
  LineGraphDescriptor<FT, LPT> descriptor_{};
};

}  // namespace lsfm
