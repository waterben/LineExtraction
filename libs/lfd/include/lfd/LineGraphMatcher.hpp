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
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <numbers>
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
  /// @brief Number of matched points nearest to a segment that support its match; at least 1.
  int point_neighbors{5};
  /// @brief Further segments of the other image each segment may be matched to, those the matched points speak for
  /// most; at least 0.
  int point_candidates{5};
  /// @brief Weight of the support of one matched point beside that of one neighboring segment; at least 0.
  /// With 0 matched points have no effect.
  FT point_weight{4};
  /// @brief The `temperature` of a pair with matched points, which judge look-alikes, so that looks count less; above
  /// 0.
  FT point_temperature{static_cast<FT>(0.4)};

  /// @brief Compare two settings.
  /// @param other The settings to compare with.
  /// @return True when every value is the same.
  bool operator==(const LineGraphMatcherOptions& other) const = default;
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
/// is each other's best. Points both images show, where given, support the
/// candidates in the same way and add candidates of their own.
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
/// the support. The work is shared between the threads of cv::parallel_for_,
/// whose number does not change the result. An image that is matched to several
/// others is prepared once with prepare(), which saves the part of the work
/// that concerns one image only.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the segments.
template <class FT, template <class> class LPT = Vec2>
class LineGraphMatcher {
 public:
  /// @brief Segment type.
  typedef LineSegment<FT, LPT> Segment;
  /// @brief Vector of segments.
  typedef std::vector<Segment> SegmentVector;
  /// @brief A point both images show: its place in the first image and in the second.
  typedef std::pair<LPT<FT>, LPT<FT>> PointMatch;
  /// @brief Points both images show, such as the matches of a point matcher, in the pixels of the segments.
  typedef std::vector<PointMatch> PointMatchVector;

  /// @brief What the matcher needs to know of one image, as prepare() returns it.
  ///
  /// It holds copies only, so the segments, the graph and the appearance matrix
  /// need not outlive it. It can take part in several matches at the same time.
  class View {
   public:
    /// @brief Create the view of an image without segments.
    View() = default;

   private:
    friend class LineGraphMatcher;

    /// @brief The settings the view was prepared with.
    LineGraphMatcherOptions<FT> options{};
    /// @brief Number of segments of the image, usable or not.
    std::size_t segments{0};
    /// @brief Number of columns of the image's appearance matrix, 0 without one.
    int columns{0};
    /// @brief Index of each usable segment in the image's segments.
    std::vector<std::size_t> index{};
    /// @brief Directed geometry of each usable segment.
    std::vector<detail::OrientedSegment> frames{};
    /// @brief CV_32F appearance row of each usable segment; empty without appearance.
    cv::Mat appearance{};
    /// @brief CV_32F graph descriptor of each usable segment; empty when it has no weight.
    cv::Mat context{};
    /// @brief Number of neighbors of each usable segment.
    std::size_t neighbor_count{0};
    /// @brief The nearest usable segments of each usable segment, `neighbor_count` for each.
    std::vector<std::size_t> neighbors{};
    /// @brief The junctions that can be matched, as node indices.
    std::vector<std::size_t> junctions{};
    /// @brief The segments of each junction, each once, as indices into the image's segments.
    std::vector<std::vector<std::size_t>> junction_lines{};
  };

  /// @brief Create a matcher.
  /// @param options The settings.
  /// @throws std::invalid_argument When a setting is outside its range.
  explicit LineGraphMatcher(const LineGraphMatcherOptions<FT>& options = LineGraphMatcherOptions<FT>())
      : options_(options), descriptor_(options.context) {
    const auto positive = [](FT value) { return std::isfinite(value) && value > 0; };
    const auto not_negative = [](FT value) { return std::isfinite(value) && value >= 0; };
    if (!not_negative(options.min_length) || !not_negative(options.context_weight) ||
        !not_negative(options.isolated_support) || !not_negative(options.point_weight))
      throw std::invalid_argument(
          "line graph matcher: min_length, context_weight, isolated_support and point_weight must be finite and >= 0");
    // The distances are summed in single precision.
    if (static_cast<double>(options.context_weight) > static_cast<double>(std::numeric_limits<float>::max()))
      throw std::invalid_argument("line graph matcher: context_weight is too large");
    if (!positive(options.temperature) || !positive(options.distance_scale) || !positive(options.angle_std) ||
        !positive(options.offset_std) || !positive(options.offset_slack) || !positive(options.point_temperature))
      throw std::invalid_argument(
          "line graph matcher: temperature, distance_scale, angle_std, offset_std, offset_slack and "
          "point_temperature must be finite and > 0");
    if (options.candidates < 1 || options.neighbors < 1 || options.iterations < 1 || options.min_common < 1 ||
        options.point_neighbors < 1 || options.point_candidates < 0)
      throw std::invalid_argument(
          "line graph matcher: candidates, neighbors, iterations, min_common and point_neighbors must be >= 1 and "
          "point_candidates >= 0");
  }

  /// @brief Get the settings.
  /// @return The settings.
  const LineGraphMatcherOptions<FT>& options() const { return options_; }

  /// @brief Do the part of the matching that concerns one image only.
  ///
  /// Matching prepared views gives the same matches as matching the images
  /// themselves, and is faster for an image that is matched more than once.
  /// @param segments Segments of the image.
  /// @param graph Graph of these segments, edge `i` belonging to segment `i`.
  /// @param appearance One row per segment, or empty, as match() takes it.
  /// @return The view, for a matcher with the same settings.
  /// @throws std::invalid_argument When the graph does not belong to the segments, or the appearance matrix does not
  ///   have one row per segment or has several channels.
  View prepare(const SegmentVector& segments, const LineGraph<FT>& graph, const cv::Mat& appearance) const {
    View ret = view(segments, graph, appearance);
    findNeighbors(ret);
    return ret;
  }

  /// @brief Match the segments and junctions of two prepared images.
  /// @param a The first image.
  /// @param b The second image.
  /// @param points Points both images show, or none, as the other overload takes them.
  /// @return The matches, as the other overload returns them.
  /// @throws std::invalid_argument When a view with segments was prepared with other settings, the two appearance
  ///   matrices had different numbers of columns, or only one image with segments had a matrix.
  LineGraphMatches<FT> match(const View& a, const View& b, const PointMatchVector& points = {}) const {
    if ((a.segments != 0 && a.options != options_) || (b.segments != 0 && b.options != options_))
      throw std::invalid_argument("line graph matcher: a view was prepared with other settings");
    return matchViews(a, b, points);
  }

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
  /// its score `s`, so smaller is better and it is never negative. With points
  /// the divisor grows by `point_weight * point_neighbors`, so the distances of
  /// matches with and without points do not compare. The distance of a junction
  /// match is the mean of the distances of the line matches the two junctions
  /// share.
  ///
  /// Points both images show help where segments look alike. Each segment is
  /// judged by the `point_neighbors` points nearest to it, which must lie at the
  /// same place as seen from the segment and from its candidate, as a
  /// neighboring segment must. Each segment may also be matched to the
  /// `point_candidates` segments these points speak for most, however unlike
  /// they look. Points may be wrong; a wrong one rarely fits a candidate.
  /// Points with a coordinate that is not finite are left out. Without points
  /// the matches are those of the segments alone.
  /// @param segments_a Segments of the first image.
  /// @param graph_a Graph of these segments, edge `i` belonging to segment `i`.
  /// @param appearance_a One row per segment of the first image, or empty.
  /// @param segments_b Segments of the second image.
  /// @param graph_b Graph of these segments.
  /// @param appearance_b One row per segment of the second image, or empty.
  /// @param points Points both images show, or none.
  /// @return The matches.
  /// @throws std::invalid_argument When a graph does not belong to its segments, an appearance matrix does not have
  ///   one row per segment or has several channels, the two matrices have different numbers of columns, or only one
  ///   image with segments has a matrix.
  LineGraphMatches<FT> match(const SegmentVector& segments_a,
                             const LineGraph<FT>& graph_a,
                             const cv::Mat& appearance_a,
                             const SegmentVector& segments_b,
                             const LineGraph<FT>& graph_b,
                             const cv::Mat& appearance_b,
                             const PointMatchVector& points = {}) const {
    View a = view(segments_a, graph_a, appearance_a);
    // Only the neighbors in the first image are asked for.
    findNeighbors(a);
    return matchViews(a, view(segments_b, graph_b, appearance_b), points);
  }

 private:
  /// @brief Smallest compatibility of two candidates that is kept.
  static constexpr double kMinCompatibility = 1e-3;
  /// @brief Added to the sum of the scores a score is divided by.
  static constexpr double kNormFloor = 1e-3;
  /// @brief No slot or node.
  static constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();
  /// @brief Number of segments of the first image whose links are kept together.
  static constexpr std::size_t kBlockRows = 8;

  /// @brief The matched points, as x and y in the first image and in the second.
  typedef std::vector<std::array<double, 4>> Places;

  /// @brief Where a matched point lies as seen from a segment of the first image.
  struct Seen {
    /// @brief Along the segment, from its midpoint.
    double along{0};
    /// @brief Across the segment.
    double across{0};
    /// @brief Distance from the midpoint.
    double reach{0};
    /// @brief Column of the point in the second image.
    double x{0};
    /// @brief Its row.
    double y{0};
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

  /// @brief The links of some successive slots, grouped by slot and then by neighbor.
  struct Links {
    /// @brief All links.
    std::vector<Link> links{};
    /// @brief End of each neighbor's group in `links`.
    std::vector<std::size_t> group_end{};
    /// @brief End of each slot's groups in `group_end`.
    std::vector<std::size_t> slot_end{};
  };

  /// @brief How a segment of the first image turns into its candidate.
  struct Turn {
    /// @brief The angle in radians.
    double angle{0};
    /// @brief Its cosine.
    double cosine{1};
    /// @brief Its sine.
    double sine{0};
  };

  /// @brief How far a neighbor's candidate may be off, in the units of the inner loop.
  struct Tolerance {
    /// @brief Tolerated difference of two turns, in radians.
    double angle_std{0};
    /// @brief Tolerated difference of an offset, as a fraction of its length.
    double offset_std{0};
    /// @brief Added to the length of an offset, in pixels.
    double slack{0};
    /// @brief Largest squared deviation kept, in standard deviations.
    double limit{0};
    /// @brief Least distance from half a turn of the difference of two directions that are close enough.
    double closeness{0};
  };

  /// @brief Where a neighbor of a segment of the first image lies, and its candidates.
  struct Neighbor {
    /// @brief Column of its midpoint relative to that of the segment.
    double dx{0};
    /// @brief Row of its midpoint relative to that of the segment.
    double dy{0};
    /// @brief Distance of the two midpoints.
    double reach{0};
    /// @brief Direction of the neighbor in radians.
    double angle{0};
    /// @brief Its first slot.
    std::size_t slot{0};
  };

  /// @brief A candidate of a neighbor with its misfit.
  struct Misfit {
    /// @brief Slot of the candidate.
    std::size_t slot{0};
    /// @brief Squared deviation from the predicted place and direction, in standard deviations.
    double error{0};
  };

  /// @brief The best junction of the other image found for a junction.
  struct Partner {
    /// @brief Place among the junctions of the other image, kNone when there is none.
    std::size_t junction{kNone};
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

  /// @brief Match two views.
  /// @param a The first image, with its neighbors.
  /// @param b The second image; its neighbors are not asked for.
  /// @param points Points both images show.
  /// @return The matches.
  LineGraphMatches<FT> matchViews(const View& a, const View& b, const PointMatchVector& points) const {
    if (a.columns != 0 && b.columns != 0 && a.columns != b.columns)
      throw std::invalid_argument("line graph matcher: the appearance matrices have " + std::to_string(a.columns) +
                                  " and " + std::to_string(b.columns) + " columns");
    if ((a.columns == 0) != (b.columns == 0) && a.segments != 0 && b.segments != 0)
      throw std::invalid_argument("line graph matcher: only one image has an appearance matrix");

    LineGraphMatches<FT> ret;
    if (a.index.empty() || b.index.empty()) return ret;
    const Places usable = options_.point_weight > 0 ? places(points) : Places{};
    const Candidates candidates = select(distances(a, b), a, b, usable);
    const std::vector<double> scores =
        relax(candidates, link(a, b, candidates), pointSupport(a, b, candidates, usable));
    ret.lines = mutualBest(scores, candidates, a, b, !usable.empty());
    ret.nodes = matchNodes(a, b, ret.lines);
    return ret;
  }

  /// @brief Collect what is known of the segments of one image that can be matched, but not their neighbors.
  /// @param segments The segments.
  /// @param graph Their graph.
  /// @param appearance Their appearance rows, or empty.
  /// @return The usable segments.
  View view(const SegmentVector& segments, const LineGraph<FT>& graph, const cv::Mat& appearance) const {
    checkAppearance(appearance, segments.size());
    const std::vector<detail::OrientedSegment> oriented = detail::orientSegments(segments, graph);
    for (const LineIncidence<FT>& incidence : graph.incidences())
      if (incidence.line >= segments.size())
        throw std::invalid_argument("line graph matcher: a node names a segment that does not exist");
    cv::Mat rows;
    if (!appearance.empty()) appearance.convertTo(rows, CV_32F);

    View ret;
    ret.options = options_;
    ret.segments = segments.size();
    ret.columns = appearance.empty() ? 0 : appearance.cols;
    for (std::size_t node = 0; node != graph.nodes().size(); ++node) {
      if (!isJunction(graph.nodes()[node])) continue;
      ret.junctions.push_back(node);
      ret.junction_lines.push_back(segmentsOf(graph, node));
    }
    const double min_length = static_cast<double>(options_.min_length);
    for (std::size_t i = 0; i != oriented.size(); ++i) {
      if (!(oriented[i].length > 0 && oriented[i].length >= min_length)) continue;
      if (!rows.empty() && !cv::checkRange(rows.row(static_cast<int>(i)))) continue;
      ret.index.push_back(i);
      ret.frames.push_back(oriented[i]);
    }
    if (!rows.empty()) ret.appearance = pickRows(rows, ret.index);
    // Segments too short to be matched still count as surroundings.
    if (options_.context_weight > 0) ret.context = descriptor_.compute(segments, graph, ret.index);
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
  /// @param a The first image.
  /// @param b The second image.
  /// @param points The matched points.
  /// @return The nearest segments of the second image for every segment of the first, ties by the lower index, and
  ///   after them those the matched points speak for most.
  Candidates select(const cv::Mat& distance, const View& a, const View& b, const Places& points) const {
    Candidates ret;
    ret.rows = static_cast<std::size_t>(distance.rows);
    ret.cols = static_cast<std::size_t>(distance.cols);
    const std::size_t nearest = std::min(ret.cols, static_cast<std::size_t>(options_.candidates));
    const std::size_t pointed =
        points.empty() ? 0 : std::min(ret.cols - nearest, static_cast<std::size_t>(options_.point_candidates));
    ret.per_row = nearest + pointed;
    ret.column.resize(ret.rows * ret.per_row);
    ret.base.resize(ret.rows * ret.per_row);

    cv::Mat column_min;
    cv::reduce(distance, column_min, 0, cv::REDUCE_MIN);
    const double temperature = static_cast<double>(points.empty() ? options_.temperature : options_.point_temperature);
    const double scale = static_cast<double>(options_.distance_scale);
    cv::parallel_for_(cv::Range(0, distance.rows), [&](const cv::Range& range) {
      // Sorting the distances themselves is faster than sorting indices to them.
      std::vector<std::pair<float, std::size_t>> order(ret.cols);
      for (int i = range.start; i != range.end; ++i) {
        const std::span<const float> row(distance.ptr<float>(i), ret.cols);
        for (std::size_t j = 0; j != ret.cols; ++j) order[j] = {row[j], j};
        std::partial_sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(nearest), order.end(),
                          [](const auto& l, const auto& r) {
                            return l.first < r.first || (l.first == r.first && l.second < r.second);
                          });
        if (pointed != 0) {
          addPointed(seenFrom(a.frames[static_cast<std::size_t>(i)], points), b, std::span(order).subspan(nearest),
                     pointed);
        }
        const double row_min = order.front().first;
        for (std::size_t c = 0; c != ret.per_row; ++c) {
          const std::size_t j = order[c].second, slot = static_cast<std::size_t>(i) * ret.per_row + c;
          const double value = order[c].first;
          const double excess = (value - row_min) + (value - column_min.at<float>(static_cast<int>(j)));
          ret.column[slot] = j;
          // Rows with huge values can have an infinite distance.
          ret.base[slot] = std::isfinite(value) ? std::exp(-excess / temperature - value / scale) : 0.0;
        }
      }
    });
    return ret;
  }

  /// @brief Keep the matched points with finite coordinates.
  /// @param points The points.
  /// @return Their places.
  static Places places(const PointMatchVector& points) {
    Places ret;
    ret.reserve(points.size());
    for (const auto& [first, second] : points) {
      const std::array<double, 4> at{static_cast<double>(getX(first)), static_cast<double>(getY(first)),
                                     static_cast<double>(getX(second)), static_cast<double>(getY(second))};
      if (std::all_of(at.begin(), at.end(), [](double v) { return std::isfinite(v); })) ret.push_back(at);
    }
    return ret;
  }

  /// @brief Find the matched points nearest to a segment of the first image.
  /// @param p The segment.
  /// @param points The matched points.
  /// @return The `point_neighbors` of them nearest to the segment, as seen from it.
  std::vector<Seen> seenFrom(const detail::OrientedSegment& p, const Places& points) const {
    const double cosine = std::cos(p.angle), sine = std::sin(p.angle);
    std::vector<std::pair<double, std::size_t>> near(points.size());
    for (std::size_t k = 0; k != points.size(); ++k) {
      const double dx = points[k][0] - p.x, dy = points[k][1] - p.y;
      // Squared distance to the segment, not to its midpoint.
      const double beyond = std::max(0.0, std::abs(cosine * dx + sine * dy) - p.length / 2);
      const double across = cosine * dy - sine * dx;
      near[k] = {beyond * beyond + across * across, k};
    }
    const std::size_t count = std::min(points.size(), static_cast<std::size_t>(options_.point_neighbors));
    std::partial_sort(near.begin(), near.begin() + static_cast<std::ptrdiff_t>(count), near.end());
    std::vector<Seen> ret(count);
    for (std::size_t c = 0; c != count; ++c) {
      const std::array<double, 4>& at = points[near[c].second];
      const double dx = at[0] - p.x, dy = at[1] - p.y;
      ret[c] = {cosine * dx + sine * dy, cosine * dy - sine * dx, std::sqrt(dx * dx + dy * dy), at[2], at[3]};
    }
    return ret;
  }

  /// @brief Compute how much matched points speak for a candidate.
  ///
  /// A point near segment `p` of the first image that `p` turns into segment
  /// `q` of the second lies at the same place as seen from `q`: as far along
  /// and across it as from `p`. It is judged as a neighboring segment is, but
  /// for the direction, which a point does not have.
  /// @param seen The points near `p`, as seen from it.
  /// @param q The candidate.
  /// @return The number of fitting points, each counted by how well it fits.
  double supportOf(const std::vector<Seen>& seen, const detail::OrientedSegment& q) const {
    const Tolerance allowed = tolerance();
    const double cosine = std::cos(q.angle), sine = std::sin(q.angle);
    double ret = 0;
    for (const Seen& point : seen) {
      const double dx = point.x - q.x, dy = point.y - q.y;
      const double along = cosine * dx + sine * dy - point.along;
      const double across = cosine * dy - sine * dx - point.across;
      const double offset = std::sqrt(along * along + across * across) /
                            (0.5 * (point.reach + std::sqrt(dx * dx + dy * dy)) + allowed.slack) / allowed.offset_std;
      const double error = offset * offset;
      if (error <= allowed.limit) ret += std::exp(-error / 2);
    }
    return ret;
  }

  /// @brief Move the segments that matched points speak for most to the front.
  /// @param seen The points near a segment of the first image, as seen from it.
  /// @param b The second image.
  /// @param others The segments of the second image that are not candidates yet, each with its distance.
  /// @param count How many to move to the front, at most as many as there are. Ties go to the smaller distance, so
  ///   without any support these are the nearest ones.
  void addPointed(const std::vector<Seen>& seen,
                  const View& b,
                  std::span<std::pair<float, std::size_t>> others,
                  std::size_t count) const {
    std::vector<std::pair<std::pair<double, float>, std::pair<float, std::size_t>>> ranked;
    ranked.reserve(others.size());
    for (const auto& other : others) ranked.push_back({{-supportOf(seen, b.frames[other.second]), other.first}, other});
    std::partial_sort(ranked.begin(), ranked.begin() + static_cast<std::ptrdiff_t>(count), ranked.end());
    for (std::size_t k = 0; k != count; ++k) others[k] = ranked[k].second;
  }

  /// @brief Compute how much the matched points support each candidate.
  ///
  /// Unlike a neighbor's candidate a matched point is sure from the start, so
  /// its support is the same in every round.
  /// @param a The first image.
  /// @param b The second image.
  /// @param candidates The candidates.
  /// @param points The matched points.
  /// @return The support of each slot, or nothing without points.
  std::vector<double> pointSupport(const View& a,
                                   const View& b,
                                   const Candidates& candidates,
                                   const Places& points) const {
    if (points.empty()) return {};
    const double weight = static_cast<double>(options_.point_weight);
    std::vector<double> ret(candidates.column.size(), 0.0);
    cv::parallel_for_(cv::Range(0, static_cast<int>(candidates.rows)), [&](const cv::Range& range) {
      for (std::size_t i = static_cast<std::size_t>(range.start); i != static_cast<std::size_t>(range.end); ++i) {
        const std::vector<Seen> seen = seenFrom(a.frames[i], points);
        for (std::size_t slot = i * candidates.per_row; slot != (i + 1) * candidates.per_row; ++slot)
          ret[slot] = weight * supportOf(seen, b.frames[candidates.column[slot]]);
      }
    });
    return ret;
  }

  /// @brief Find the segments nearest to each usable segment of an image.
  /// @param image The image. Every segment gets up to `neighbors` others by the distance of their midpoints, ties by
  ///   the lower index.
  void findNeighbors(View& image) const {
    const std::vector<detail::OrientedSegment>& frames = image.frames;
    if (frames.empty()) return;
    const std::size_t count = std::min(frames.size() - 1, static_cast<std::size_t>(options_.neighbors));
    image.neighbor_count = count;
    image.neighbors.resize(frames.size() * count);
    if (count == 0) return;
    cv::parallel_for_(cv::Range(0, static_cast<int>(frames.size())), [&](const cv::Range& range) {
      std::vector<double> squares(frames.size()), sorted;
      std::vector<std::pair<double, std::size_t>> near;
      for (std::size_t i = static_cast<std::size_t>(range.start); i != static_cast<std::size_t>(range.end); ++i) {
        for (std::size_t k = 0; k != frames.size(); ++k) {
          const double dx = frames[k].x - frames[i].x, dy = frames[k].y - frames[i].y;
          squares[k] = dx * dx + dy * dy;
        }
        // The segment itself is among the nearest, at distance 0.
        sorted = squares;
        const auto last = sorted.begin() + static_cast<std::ptrdiff_t>(count);
        std::nth_element(sorted.begin(), last, sorted.end());
        // std::hypot orders the few that are left. The margin keeps all that rounding could bring among the nearest.
        const double most = *last * (1 + 1e-9);
        near.clear();
        for (std::size_t k = 0; k != frames.size(); ++k)
          if (k != i && !(squares[k] > most))
            near.emplace_back(std::hypot(frames[k].x - frames[i].x, frames[k].y - frames[i].y), k);
        const auto end = near.begin() + static_cast<std::ptrdiff_t>(count);
        std::partial_sort(near.begin(), end, near.end());
        std::transform(near.begin(), end, image.neighbors.begin() + static_cast<std::ptrdiff_t>(i * count),
                       [](const auto& entry) { return entry.second; });
      }
    });
  }

  /// @brief Find for every candidate the neighbors' candidates that fit it.
  /// @param a The first image.
  /// @param b The second image.
  /// @param candidates The candidates.
  /// @return The links of all slots, in blocks of `kBlockRows` segments of the first image.
  std::vector<Links> link(const View& a, const View& b, const Candidates& candidates) const {
    std::vector<double> angles(candidates.column.size());
    std::transform(candidates.column.begin(), candidates.column.end(), angles.begin(),
                   [&b](std::size_t column) { return b.frames[column].angle; });
    const Tolerance allowed = tolerance();
    std::vector<Links> ret((candidates.rows + kBlockRows - 1) / kBlockRows);
    cv::parallel_for_(cv::Range(0, static_cast<int>(ret.size())), [&](const cv::Range& range) {
      std::vector<Neighbor> neighbors(a.neighbor_count);
      std::vector<Misfit> fitting(candidates.per_row);
      for (std::size_t block = static_cast<std::size_t>(range.start); block != static_cast<std::size_t>(range.end);
           ++block) {
        const std::size_t end = std::min(candidates.rows, (block + 1) * kBlockRows);
        for (std::size_t i = block * kBlockRows; i != end; ++i) {
          for (std::size_t k = 0; k != neighbors.size(); ++k)
            neighbors[k] = neighborOf(a, i, a.neighbors[i * neighbors.size() + k], candidates.per_row);
          for (std::size_t slot = i * candidates.per_row; slot != (i + 1) * candidates.per_row; ++slot)
            linkSlot(a.frames[i], candidates.column[slot], neighbors, b, candidates, angles, allowed, fitting,
                     ret[block]);
        }
      }
    });
    return ret;
  }

  /// @brief Convert the settings for the inner loop.
  /// @return The tolerances.
  Tolerance tolerance() const {
    const double angle_std = static_cast<double>(options_.angle_std) * std::numbers::pi / 180;
    // exp(-limit / 2) is the smallest compatibility kept.
    const double limit = -2 * std::log(kMinCompatibility);
    // Two directions, both within half a turn of 0, are close when they differ by nearly nothing or by nearly a full
    // turn. The margin leaves every case that rounding could decide to the exact test.
    return {angle_std, static_cast<double>(options_.offset_std), static_cast<double>(options_.offset_slack), limit,
            std::numbers::pi - std::sqrt(limit) * angle_std - 1e-9};
  }

  /// @brief Describe a neighbor as seen from a segment.
  /// @param a The first image.
  /// @param i The segment.
  /// @param k Its neighbor.
  /// @param per_row Number of candidates of each segment.
  /// @return Where the neighbor lies, and its first slot.
  static Neighbor neighborOf(const View& a, std::size_t i, std::size_t k, std::size_t per_row) {
    const detail::OrientedSegment &p = a.frames[i], &n = a.frames[k];
    const double dx = n.x - p.x, dy = n.y - p.y;
    return {dx, dy, std::hypot(dx, dy), n.angle, k * per_row};
  }

  /// @brief Append the links of one slot.
  ///
  /// If segment `p` of the first image is segment `j` of the second, the turn
  /// between them moves each neighbor to a predicted place and direction. The
  /// neighbor's candidates near them are linked.
  /// @param p The segment of the first image.
  /// @param j The candidate of `p`.
  /// @param neighbors The neighbors of `p`.
  /// @param b The second image.
  /// @param candidates The candidates.
  /// @param angles Direction of the candidate of each slot.
  /// @param tolerance How far a candidate may be off.
  /// @param fitting Space for the candidates of one neighbor.
  /// @param links Where to append.
  static void linkSlot(const detail::OrientedSegment& p,
                       std::size_t j,
                       const std::vector<Neighbor>& neighbors,
                       const View& b,
                       const Candidates& candidates,
                       const std::vector<double>& angles,
                       const Tolerance& tolerance,
                       std::vector<Misfit>& fitting,
                       Links& links) {
    const double angle = b.frames[j].angle - p.angle;
    const Turn turn{angle, std::cos(angle), std::sin(angle)};
    for (const Neighbor& neighbor : neighbors) {
      const std::size_t count = findFitting(turn, neighbor, b, j, candidates, angles, tolerance, fitting);
      if (count == 0) continue;
      for (std::size_t c = 0; c != count; ++c)
        links.links.push_back(
            {static_cast<std::uint32_t>(fitting[c].slot), static_cast<float>(std::exp(-fitting[c].error / 2))});
      links.group_end.push_back(links.links.size());
    }
    links.slot_end.push_back(links.group_end.size());
  }

  /// @brief Find the candidates of one neighbor that fit one candidate of a segment.
  ///
  /// This is the innermost part of the matching. Which candidates fit is as
  /// good as random, so they are written always and counted only when they fit,
  /// which costs less than a mispredicted branch.
  /// @param turn How the segment turns into its candidate.
  /// @param neighbor The neighbor.
  /// @param b The second image.
  /// @param j The candidate of the segment.
  /// @param candidates The candidates.
  /// @param angles Direction of the candidate of each slot.
  /// @param tolerance How far a candidate may be off.
  /// @param fitting Where to write them, with room for all candidates of a segment.
  /// @return The number of candidates that fit.
  static std::size_t findFitting(const Turn& turn,
                                 const Neighbor& neighbor,
                                 const View& b,
                                 std::size_t j,
                                 const Candidates& candidates,
                                 const std::vector<double>& angles,
                                 const Tolerance& tolerance,
                                 std::vector<Misfit>& fitting) {
    const double direction = neighbor.angle + turn.angle;
    const double wrapped = wrapAngle(direction);
    std::size_t close = 0;
    for (std::size_t slot = neighbor.slot; slot != neighbor.slot + candidates.per_row; ++slot) {
      fitting[close].slot = slot;
      close += static_cast<std::size_t>(std::abs(std::abs(wrapped - angles[slot]) - std::numbers::pi) >=
                                        tolerance.closeness);
    }

    const detail::OrientedSegment& q = b.frames[j];
    const double offset_x = turn.cosine * neighbor.dx - turn.sine * neighbor.dy;
    const double offset_y = turn.sine * neighbor.dx + turn.cosine * neighbor.dy;
    std::size_t count = 0;
    for (std::size_t c = 0; c != close; ++c) {
      const std::size_t slot = fitting[c].slot, l = candidates.column[slot];
      const detail::OrientedSegment& r = b.frames[l];
      const double angle = wrapAngle(direction - r.angle) / tolerance.angle_std;
      const double rx = r.x - q.x, ry = r.y - q.y;
      // std::hypot guards against overflow, which pixel offsets cannot reach, and is several times slower.
      const double off_x = offset_x - rx, off_y = offset_y - ry;
      const double offset = std::sqrt(off_x * off_x + off_y * off_y) /
                            (0.5 * (neighbor.reach + std::sqrt(rx * rx + ry * ry)) + tolerance.slack) /
                            tolerance.offset_std;
      const double error = angle * angle + offset * offset;
      fitting[count] = {slot, error};
      count += static_cast<std::size_t>(l != j && error <= tolerance.limit);
    }
    return count;
  }

  /// @brief Bring an angle to half a turn around 0.
  /// @param angle The angle in radians, a sum of a few directions.
  /// @return The same direction, from -pi to pi but for rounding.
  static double wrapAngle(double angle) {
    // Rounds as std::nearbyint does, but inline. Halves go either way, which gives -pi or pi.
    const double turns = angle * (0.5 * std::numbers::inv_pi);
    return angle - 2 * std::numbers::pi * static_cast<int>(turns + std::copysign(0.5, turns));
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
  /// @param blocks Their links.
  /// @param fixed The support of each slot that is the same in every round, or nothing.
  /// @return The score of each slot after the last round.
  std::vector<double> relax(const Candidates& candidates,
                            const std::vector<Links>& blocks,
                            const std::vector<double>& fixed) const {
    const double isolated = static_cast<double>(options_.isolated_support);
    std::vector<double> scores = candidates.base;
    std::vector<double> belief = normalized(candidates, scores);
    for (int round = 0; round != options_.iterations; ++round) {
      cv::parallel_for_(cv::Range(0, static_cast<int>(blocks.size())), [&](const cv::Range& range) {
        for (std::size_t block = static_cast<std::size_t>(range.start); block != static_cast<std::size_t>(range.end);
             ++block) {
          const Links& links = blocks[block];
          const std::size_t first = block * kBlockRows * candidates.per_row;
          std::size_t group = 0, i = 0;
          for (std::size_t s = 0; s != links.slot_end.size(); ++s) {
            double support = fixed.empty() ? 0.0 : fixed[first + s];
            // Each neighbor counts once, with its best fitting candidate.
            for (; group != links.slot_end[s]; ++group) {
              double best = 0;
              for (; i != links.group_end[group]; ++i)
                best = std::max(best, static_cast<double>(links.links[i].compatibility) * belief[links.links[i].slot]);
              support += best;
            }
            scores[first + s] = candidates.base[first + s] * (isolated + support);
          }
        }
      });
      belief = normalized(candidates, scores);
    }
    return scores;
  }

  /// @brief Keep the pairs that are each other's best.
  /// @param scores The score of each slot.
  /// @param candidates The candidates.
  /// @param a The first image.
  /// @param b The second image.
  /// @param points Whether matched points supported the candidates.
  /// @return The line matches by ascending distance.
  std::vector<DescriptorMatch<FT>> mutualBest(const std::vector<double>& scores,
                                              const Candidates& candidates,
                                              const View& a,
                                              const View& b,
                                              bool points) const {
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

    // The most support a candidate can have.
    const double point_most =
        points ? static_cast<double>(options_.point_weight) * static_cast<double>(options_.point_neighbors) : 0.0;
    const double most =
        static_cast<double>(options_.isolated_support) + static_cast<double>(options_.neighbors) + point_most;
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
  /// @return True for more common segments, then a smaller distance, then the lower place.
  static bool improves(const Partner& candidate, const Partner& current) {
    if (current.junction == kNone || candidate.common != current.common) return candidate.common > current.common;
    if (candidate.distance != current.distance) return candidate.distance < current.distance;
    return candidate.junction < current.junction;
  }

  /// @brief Match the junctions whose segments are matched.
  /// @param a The first image.
  /// @param b The second image.
  /// @param lines The line matches.
  /// @return The pairs of junctions that are each other's best, by ascending distance.
  std::vector<DescriptorMatch<FT>> matchNodes(const View& a,
                                              const View& b,
                                              const std::vector<DescriptorMatch<FT>>& lines) const {
    std::vector<const DescriptorMatch<FT>*> match_of(a.segments, nullptr);
    for (const DescriptorMatch<FT>& line : lines) match_of[static_cast<std::size_t>(line.queryIdx)] = &line;
    // Junctions are counted by their place among those of their image, which ascends with the node index.
    std::vector<std::vector<std::size_t>> junctions_of(b.segments);
    for (std::size_t place = 0; place != b.junctions.size(); ++place)
      for (const std::size_t line : b.junction_lines[place]) junctions_of[line].push_back(place);

    std::vector<Partner> of_a(a.junctions.size()), of_b(b.junctions.size());
    for (std::size_t place = 0; place != a.junctions.size(); ++place) {
      // Number of common segments and sum of their distances, per junction of b.
      std::map<std::size_t, std::pair<int, double>> shared;
      for (const std::size_t line : a.junction_lines[place]) {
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
        if (improves({other, common, mean}, of_a[place])) of_a[place] = {other, common, mean};
        if (improves({place, common, mean}, of_b[other])) of_b[other] = {place, common, mean};
      }
    }

    std::vector<DescriptorMatch<FT>> ret;
    for (std::size_t place = 0; place != of_a.size(); ++place) {
      const Partner& partner = of_a[place];
      if (partner.junction == kNone || of_b[partner.junction].junction != place) continue;
      ret.emplace_back(static_cast<int>(a.junctions[place]), static_cast<int>(b.junctions[partner.junction]),
                       static_cast<FT>(partner.distance));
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
