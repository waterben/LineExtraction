//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_graph.hpp
/// @brief Graph of line segments: which segments meet, where, and how certainly.

#pragma once

#include <edge/edge_segment.hpp>
#include <edge/nfa.hpp>
#include <geometry/line.hpp>
#include <lsd/line_uncertainty.hpp>
#include <lsd/lsd_base.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace lsfm {

/// @brief What a node of a line graph is.
enum class LineNodeType : std::uint8_t {
  /// @brief One segment ends here and meets no other.
  Endpoint,
  /// @brief Two pieces of one edge chain in nearly the same direction: a curve, or a split straight edge.
  Bend,
  /// @brief Two pieces of one edge chain: the edge bends here.
  Corner,
  /// @brief Two segments of different edge chains end here.
  L,
  /// @brief One segment ends on a straight line that continues on both sides.
  T,
  /// @brief Three segments end here, no two of them in line (arrows included).
  Y,
  /// @brief Two straight lines cross.
  X,
  /// @brief Any other meeting of more than three branches.
  Multi
};

/// @brief How a segment takes part in a node.
enum class LineNodeRole : std::uint8_t {
  /// @brief The directed edge starts at the node.
  Start,
  /// @brief The directed edge ends at the node.
  End,
  /// @brief The node lies inside the segment, which passes through it.
  Through
};

/// @brief One segment's part in one node.
/// @tparam FT Floating-point type.
template <class FT>
struct LineIncidence {
  /// @brief Index of the segment, and of its edge.
  std::size_t line{0};
  /// @brief How the segment meets the node.
  LineNodeRole role{LineNodeRole::Start};
  /// @brief Node position along the directed edge, in pixels from its start.
  FT position{0};
  /// @brief Signed distance of the node to the segment's line, in pixels.
  FT distance{0};
};

/// @brief A point where segments end or meet.
/// @tparam FT Floating-point type.
template <class FT>
struct LineNode {
  /// @brief What meets here.
  LineNodeType type{LineNodeType::Endpoint};
  /// @brief Sub-pixel position; pixel centers have integer coordinates.
  Vec2<FT> position{Vec2<FT>(0, 0)};
  /// @brief Covariance of the position: xx, xy, yy, in square pixels.
  std::array<FT, 3> covariance{};
  /// @brief -log10 of the number of false alarms; larger is more certain, 0 if untested.
  FT log_nfa{0};
  /// @brief Whether the junction passed the a-contrario test.
  bool validated{false};
  /// @brief Whether the junction may come from one object in front of another (T junctions).
  bool occlusion{false};
  /// @brief First of the node's incidences in LineGraph::incidences().
  std::size_t first{0};
  /// @brief Number of the node's incidences.
  std::size_t count{0};
};

/// @brief A segment as a directed edge.
///
/// The edge runs so that its brighter side lies along the normal of the line
/// from its start to its end, on the right hand in an image whose y axis points
/// down. A step from dark to bright and one from bright to dark at the same
/// place are therefore two different edges.
/// @tparam FT Floating-point type.
template <class FT>
struct LineEdge {
  /// @brief Node the edge starts at.
  std::size_t start{0};
  /// @brief Node the edge ends at.
  std::size_t end{0};
  /// @brief Edge chain the segment was split from, -1 if unknown.
  std::ptrdiff_t chain{-1};
  /// @brief Whether the edge runs from the segment's end point to its start point.
  bool reversed{false};
  /// @brief Mean gradient across the segment, never negative; 0 without gradients.
  FT contrast{0};
  /// @brief Whether the segment is the bar of a T, the front edge if that is an occlusion.
  bool occluder{false};
  /// @brief Whether a straight continuation of the segment has the opposite contrast.
  bool contrast_reversal{false};
  /// @brief Uncertainty of the segment's line.
  LineUncertainty<FT> uncertainty{};
};

/// @brief Junctions as constraints for a reconstruction, in flat arrays.
///
/// Junction `j` says that the lines `lines[offsets[j]]` to
/// `lines[offsets[j + 1] - 1]` pass through one point, seen at `positions[j]`.
/// @tparam FT Floating-point type.
template <class FT>
struct JunctionConstraints {
  /// @brief Index of each junction's node in the graph.
  std::vector<std::size_t> nodes{};
  /// @brief Type of each junction.
  std::vector<LineNodeType> types{};
  /// @brief Image position of each junction.
  std::vector<Vec2<FT>> positions{};
  /// @brief Covariance of each position: xx, xy, yy.
  std::vector<std::array<FT, 3>> covariances{};
  /// @brief 1 for a T junction, whose lines may not meet in space, else 0. A crossing (X, or a Multi that a
  /// segment passes through) is not marked, but can be accidental too: see `types` and `roles`.
  std::vector<std::uint8_t> occlusions{};
  /// @brief Start of each junction's lines, and the total at the end.
  std::vector<std::size_t> offsets{};
  /// @brief Segment indices, junction by junction.
  std::vector<std::size_t> lines{};
  /// @brief Role of each entry of `lines`.
  std::vector<LineNodeRole> roles{};
};

/// @brief Line segments as a directed graph.
///
/// Edge `i` is segment `i` of the detection the graph was built from. A segment
/// that crosses a node stays one edge and is listed there as passing through.
/// @tparam FT Floating-point type.
template <class FT>
class LineGraph {
 public:
  /// @brief Node type.
  typedef LineNode<FT> Node;
  /// @brief Edge type.
  typedef LineEdge<FT> Edge;
  /// @brief Incidence type.
  typedef LineIncidence<FT> Incidence;

  /// @brief Create an empty graph.
  LineGraph() = default;

  /// @brief Create a graph from its parts.
  /// @param nodes The nodes, their incidence ranges filling `incidences` in order.
  /// @param edges The edges, one per segment.
  /// @param incidences The incidences, node by node.
  LineGraph(std::vector<Node> nodes, std::vector<Edge> edges, std::vector<Incidence> incidences)
      : nodes_(std::move(nodes)), edges_(std::move(edges)), incidences_(std::move(incidences)) {}

  /// @brief Get the nodes: junctions first, then free endpoints.
  /// @return The nodes.
  const std::vector<Node>& nodes() const { return nodes_; }

  /// @brief Get the edges, one per segment and in the segments' order.
  /// @return The edges.
  const std::vector<Edge>& edges() const { return edges_; }

  /// @brief Get all incidences, node by node.
  /// @return The incidences.
  const std::vector<Incidence>& incidences() const { return incidences_; }

  /// @brief Get the segments that take part in one node.
  /// @param node Index of the node.
  /// @return The node's incidences.
  /// @throws std::out_of_range When there is no such node.
  std::span<const Incidence> incidences(std::size_t node) const {
    const Node& n = nodes_.at(node);
    return std::span<const Incidence>(incidences_).subspan(n.first, n.count);
  }

  /// @brief Get the junctions as point-on-line constraints.
  /// @param validated_only Whether to leave out junctions that were not validated.
  /// @return The constraints; free endpoints and bends, which fix no point, are never part of them.
  JunctionConstraints<FT> constraints(bool validated_only = true) const {
    JunctionConstraints<FT> ret;
    ret.offsets.push_back(0);
    for (std::size_t i = 0; i != nodes_.size(); ++i) {
      const Node& node = nodes_[i];
      if (node.type == LineNodeType::Endpoint || node.type == LineNodeType::Bend) continue;
      if (validated_only && !node.validated) continue;
      ret.nodes.push_back(i);
      ret.types.push_back(node.type);
      ret.positions.push_back(node.position);
      ret.covariances.push_back(node.covariance);
      ret.occlusions.push_back(node.occlusion ? 1 : 0);
      for (const Incidence& incidence : incidences(i)) {
        ret.lines.push_back(incidence.line);
        ret.roles.push_back(incidence.role);
      }
      ret.offsets.push_back(ret.lines.size());
    }
    return ret;
  }

 private:
  std::vector<Node> nodes_{};
  std::vector<Edge> edges_{};
  std::vector<Incidence> incidences_{};
};

/// @brief Settings of LineGraphBuilder.
/// @tparam FT Floating-point type.
template <class FT>
struct LineGraphOptions {
  /// @brief Shortest segment that takes part in a junction, in pixels; 0 lets every segment.
  ///
  /// A shorter segment still has its edge and its two endpoint nodes. Textured photos hold many thousands of
  /// such pieces, and searching them for junctions costs most of the time.
  FT min_length{0};
  /// @brief Farthest a segment may end before a junction, in pixels.
  FT max_gap{5};
  /// @brief Farthest a segment may run past a junction and still end at it, in pixels.
  FT max_overshoot{3};
  /// @brief Farthest a junction may lie from the line of any of its segments, in pixels.
  FT max_distance{1};
  /// @brief Least angle between two lines of different chains that meet, in degrees.
  FT min_angle{15};
  /// @brief Largest bend at which two branches still count as one straight line, in degrees.
  FT straight_tolerance{15};
  /// @brief Standard deviation of a detected end point along its line, in pixels.
  FT end_std{2};
  /// @brief Whether to dissolve junctions that fail the a-contrario test.
  bool validate{true};
  /// @brief Least -log10(NFA) of a junction. In theory 0 allows one false
  /// alarm per image; neighboring gradients share pixels, though, so chance
  /// agrees more often than the test assumes, which the default makes up for.
  FT log_eps{static_cast<FT>(2.5)};
  /// @brief Pixels tested along each branch, more where a gap must be bridged.
  int branch_length{6};
  /// @brief Error model of the segments' support points.
  LineUncertaintyOptions<FT> uncertainty{};
};

/// @brief Builds a LineGraph from detected line segments.
///
/// Two segments are candidates for a common node where their lines intersect
/// next to an end of, or inside, both. Candidates are joined greedily, closest
/// first, as long as one point still lies on all their lines. That point is the
/// least-squares intersection weighted by each line's uncertainty; a weak pull
/// to the segments' ends keeps it defined for shallow bends.
///
/// A junction is then tested against chance, following the a-contrario
/// junctions of Xia, Delon and Gousseau (2014): along each branch, starting at
/// the junction, the gradients pointing across the branch, to the side the
/// segment's contrast predicts, are counted. The weakest branch decides: with
/// `B` the binomial tail of its count and `M` branches, the number of false
/// alarms is `N * B^M`, `N` being the number of positions and branch directions
/// an image offers. While that number is too large, the weakest branch leaves.
///
/// A segment without a direction, such as an empty one, or with a coordinate
/// that is not finite, meets nothing: its two endpoints have a NaN position and
/// an infinite covariance.
/// @tparam FT Floating-point type.
/// @tparam LPT Point template of the segments.
template <class FT, template <class> class LPT = Vec2>
class LineGraphBuilder {
 public:
  /// @brief Segment type.
  typedef LineSegment<FT, LPT> Segment;
  /// @brief Vector of segments.
  typedef std::vector<Segment> SegmentVector;

  /// @brief Create a builder.
  /// @param options The settings.
  /// @throws std::invalid_argument When a setting is outside its range.
  explicit LineGraphBuilder(const LineGraphOptions<FT>& options = LineGraphOptions<FT>()) : options_(options) {
    if (!(options.max_gap >= 0) || !(options.max_overshoot >= 0) || !(options.max_distance > 0))
      throw std::invalid_argument("line graph: max_gap, max_overshoot must be >= 0 and max_distance > 0");
    if (!(options.min_length >= 0)) throw std::invalid_argument("line graph: min_length must be >= 0");
    if (!(options.min_angle > 0 && options.min_angle < 90) ||
        !(options.straight_tolerance >= 0 && options.straight_tolerance < 90))
      throw std::invalid_argument("line graph: min_angle and straight_tolerance must be below 90 degrees");
    if (!(options.end_std > 0) || options.branch_length < 1)
      throw std::invalid_argument("line graph: end_std must be > 0 and branch_length >= 1");
    if (!(options.uncertainty.min_point_std > 0) || !(options.uncertainty.correlation_length > 0) ||
        !(options.uncertainty.common_std >= 0))
      throw std::invalid_argument("line graph: min_point_std, correlation_length must be > 0 and common_std >= 0");
  }

  /// @brief Get the settings.
  /// @return The settings.
  const LineGraphOptions<FT>& options() const { return options_; }

  /// @brief Build the graph of a detector's last detection.
  ///
  /// Support points are used from a detector derived from LsdExt, edge chains
  /// and gradients from one that offers them. Without the `gx` and `gy` image data nothing can be validated.
  /// @tparam DETECTOR A detector derived from LsdBase.
  /// @param detector The detector, after detect().
  /// @return The graph.
  template <class DETECTOR>
  LineGraph<FT> build(const DETECTOR& detector) const {
    const cv::Mat gx = detector.imageData("gx"), gy = detector.imageData("gy");
    if constexpr (decltype(offersSupport(&detector))::value) {
      EdgeSegmentVector chains;
      if constexpr (requires { detector.segments(); }) chains = detector.segments();
      return build(detector.lineSegments(), detector.lineSupportSegments(), detector.points(), chains, gx, gy);
    } else {
      return build(detector.lineSegments(), gx, gy);
    }
  }

  /// @brief Build the graph of segments without support points.
  /// @param segments The segments.
  /// @param gx Gradient in x, single channel; empty to skip the validation.
  /// @param gy Gradient in y, as gx.
  /// @return The graph.
  /// @throws std::invalid_argument When the gradients differ in size or have several channels.
  LineGraph<FT> build(const SegmentVector& segments,
                      const cv::Mat& gx = cv::Mat(),
                      const cv::Mat& gy = cv::Mat()) const {
    std::vector<LineUncertainty<FT>> uncertainties;
    uncertainties.reserve(segments.size());
    for (const Segment& segment : segments)
      uncertainties.push_back(estimateLineUncertainty(segment, options_.uncertainty));
    return assemble(segments, uncertainties, std::vector<std::ptrdiff_t>(segments.size(), -1), gx, gy);
  }

  /// @brief Build the graph of segments with their support.
  /// @tparam POINTS Random-access container of support points.
  /// @param segments The segments.
  /// @param supports The range of support points of each segment.
  /// @param points The support points.
  /// @param chains The edge chains the segments were split from, as ranges of `points`; may be empty.
  /// @param gx Gradient in x, single channel; empty to skip the validation.
  /// @param gy Gradient in y, as gx.
  /// @return The graph.
  /// @throws std::invalid_argument When the supports do not fit the segments or the points, or the gradients
  ///   differ in size or have several channels.
  template <class POINTS>
  LineGraph<FT> build(const SegmentVector& segments,
                      const EdgeSegmentVector& supports,
                      const POINTS& points,
                      const EdgeSegmentVector& chains,
                      const cv::Mat& gx = cv::Mat(),
                      const cv::Mat& gy = cv::Mat()) const {
    if (supports.size() != segments.size())
      throw std::invalid_argument("line graph: every segment needs one support range");
    std::vector<LineUncertainty<FT>> uncertainties;
    uncertainties.reserve(segments.size());
    for (std::size_t i = 0; i != segments.size(); ++i) {
      const EdgeSegment& support = supports[i];
      if (support.begin() > support.end() || support.end() > points.size())
        throw std::invalid_argument("line graph: a support range lies outside the points");
      uncertainties.push_back(
          estimateLineUncertainty(segments[i], points.begin() + static_cast<std::ptrdiff_t>(support.begin()),
                                  points.begin() + static_cast<std::ptrdiff_t>(support.end()), options_.uncertainty));
    }
    return assemble(segments, uncertainties, findChains(supports, chains), gx, gy);
  }

 private:
  // Only LsdExt promises one support range per segment, in the segments' order.
  template <class PT>
  static std::true_type offersSupport(const LsdExt<FT, LPT, PT>* detector);
  static std::false_type offersSupport(const void* detector);

  // How a segment is attached to a cluster, relative to the segment itself.
  enum class Side : std::uint8_t { Start, End, Through };

  struct Member {
    /// @brief Index of the segment.
    std::size_t line;
    /// @brief Where the segment is attached.
    Side side;
    /// @brief Whether both name the same place of the same segment.
    /// @param rhs The other member.
    /// @return True if they are equal.
    bool operator==(const Member& rhs) const { return line == rhs.line && side == rhs.side; }
  };

  typedef std::vector<Member> Members;

  struct Point {
    /// @brief Column in pixels.
    double x;
    /// @brief Row in pixels.
    double y;
  };

  // A segment's geometry in double precision: position s along (ny, -nx), from
  // begin up to end. A segment with swapped end points starts at end.
  struct Ray {
    /// @brief X component of the line's unit normal.
    double nx;
    /// @brief Y component of the line's unit normal.
    double ny;
    /// @brief Distance of the line to the origin, along the normal.
    double d;
    /// @brief Lowest position on the segment.
    double begin;
    /// @brief Highest position on the segment.
    double end;
    /// @brief Position where the offset and angle errors are independent.
    double anchor;
    /// @brief Variance of the line's offset at the anchor.
    double offset_variance;
    /// @brief Variance of the line's angle.
    double angle_variance;
    /// @brief Whether the segment itself runs from `end` to `begin`.
    bool swapped;

    /// @brief Whether the geometry is finite and has a direction.
    /// @return False for a segment that can take part in no junction.
    bool usable() const {
      return std::isfinite(d) && std::isfinite(begin) && std::isfinite(end) && nx * nx + ny * ny > 0.25;
    }
    /// @brief Position of a point's foot on the line.
    /// @param p The point.
    /// @return The position along the line.
    double project(const Point& p) const { return ny * p.x - nx * p.y; }
    /// @brief Signed distance of a point to the line.
    /// @param p The point.
    /// @return The distance along the normal.
    double distance(const Point& p) const { return nx * p.x + ny * p.y - d; }
    /// @brief Point at a position on the line.
    /// @param s The position along the line.
    /// @return The point.
    Point at(double s) const { return Point{nx * d + ny * s, ny * d - nx * s}; }
    /// @brief Variance of the line across itself at a position.
    /// @param s The position along the line.
    /// @return The variance along the normal.
    double varianceAt(double s) const { return offset_variance + (s - anchor) * (s - anchor) * angle_variance; }
    /// @brief How far a point lies beyond one end.
    /// @param side The end, Start for `begin`.
    /// @param p The point.
    /// @return The distance along the line, negative on the segment's side of the end.
    double beyond(Side side, const Point& p) const {
      const double s = project(p);
      return side == Side::Start ? begin - s : s - end;
    }
  };

  struct Candidate {
    /// @brief Cost of joining the two; the cheapest pair is joined first.
    double cost;
    /// @brief The first of the two.
    Member a;
    /// @brief The second of the two.
    Member b;
  };

  struct Cluster {
    /// @brief The segments that meet.
    Members members{};
    /// @brief Where they meet.
    Point position{0, 0};
    /// @brief -log10 of the number of false alarms, 0 if untested.
    double log_nfa{0};
    /// @brief Whether the cluster passed the a-contrario test.
    bool validated{false};
  };

  struct Fit {
    /// @brief The point closest to all lines, weighted by their uncertainty.
    Point position;
    /// @brief Covariance of the position: xx, xy, yy.
    std::array<double, 3> covariance;
  };

  struct Branch {
    /// @brief Index into the cluster's members.
    std::size_t member;
    /// @brief X component of the unit direction away from the node.
    double dx;
    /// @brief Y component of the unit direction away from the node.
    double dy;
  };

  static constexpr double kPi = 3.14159265358979323846;
  // Half the opening angle of an aligned gradient, 22.5 degrees, over a half turn.
  static constexpr double kAlignedShare = 0.125;
  // Number of branch directions told apart, one per opening angle.
  static constexpr double kDirections = 8;

  LineGraphOptions<FT> options_;

  static std::vector<std::ptrdiff_t> findChains(const EdgeSegmentVector& supports, const EdgeSegmentVector& chains) {
    std::vector<std::size_t> order(chains.size());
    for (std::size_t i = 0; i != order.size(); ++i) order[i] = i;
    std::sort(order.begin(), order.end(),
              [&](std::size_t a, std::size_t b) { return chains[a].begin() < chains[b].begin(); });
    std::vector<std::ptrdiff_t> ret;
    ret.reserve(supports.size());
    for (const EdgeSegment& support : supports) {
      auto after = std::upper_bound(order.begin(), order.end(), support.begin(),
                                    [&](std::size_t begin, std::size_t i) { return begin < chains[i].begin(); });
      const bool found = after != order.begin() && support.end() <= chains[*(after - 1)].end();
      ret.push_back(found ? static_cast<std::ptrdiff_t>(*(after - 1)) : -1);
    }
    return ret;
  }

  static std::vector<Ray> toRays(const SegmentVector& segments, const std::vector<LineUncertainty<FT>>& uncertainties) {
    std::vector<Ray> rays;
    rays.reserve(segments.size());
    for (std::size_t i = 0; i != segments.size(); ++i) {
      const Segment& s = segments[i];
      const LineUncertainty<FT>& u = uncertainties[i];
      const bool swapped = s.start() > s.end();
      rays.push_back(Ray{static_cast<double>(s.normalX()), static_cast<double>(s.normalY()),
                         static_cast<double>(s.originDist()), static_cast<double>(swapped ? s.end() : s.start()),
                         static_cast<double>(swapped ? s.start() : s.end()), static_cast<double>(u.anchor),
                         static_cast<double>(u.offset_variance), static_cast<double>(u.angle_variance), swapped});
    }
    return rays;
  }

  // Pairs of segments of at least min_length that come within max_gap of a common point, each once, the lower
  // index first, in ascending order.
  std::vector<std::pair<std::size_t, std::size_t>> nearPairs(const std::vector<Ray>& rays) const {
    const double gap = static_cast<double>(options_.max_gap) + 1;
    const double cell = std::max(16.0, 4 * gap);
    const double step = cell / 2;
    const double reach = gap + step / 2;
    const double shortest = static_cast<double>(options_.min_length);
    typedef std::pair<std::int64_t, std::int64_t> Cell;
    std::vector<std::pair<Cell, std::size_t>> entries;
    // Segment i takes the places [offsets[i], offsets[i + 1]) of `places` below.
    std::vector<std::size_t> offsets(rays.size() + 1, 0);
    for (std::size_t i = 0; i != rays.size(); ++i) {
      offsets[i + 1] = offsets[i];
      const double length = rays[i].end - rays[i].begin;
      if (!rays[i].usable() || length < shortest) continue;
      const std::size_t first = entries.size();
      const auto steps = static_cast<std::size_t>(std::ceil(length / step));
      for (std::size_t k = 0; k <= steps; ++k) {
        const Point p = rays[i].at(rays[i].begin + std::min(length, static_cast<double>(k) * step));
        const auto x0 = static_cast<std::int64_t>(std::floor((p.x - reach) / cell));
        const auto x1 = static_cast<std::int64_t>(std::floor((p.x + reach) / cell));
        const auto y0 = static_cast<std::int64_t>(std::floor((p.y - reach) / cell));
        const auto y1 = static_cast<std::int64_t>(std::floor((p.y + reach) / cell));
        for (std::int64_t y = y0; y <= y1; ++y)
          for (std::int64_t x = x0; x <= x1; ++x) entries.emplace_back(Cell(y, x), i);
      }
      const auto begin = entries.begin() + static_cast<std::ptrdiff_t>(first);
      std::sort(begin, entries.end());
      entries.erase(std::unique(begin, entries.end()), entries.end());
      offsets[i + 1] += entries.size() - first;
    }
    std::sort(entries.begin(), entries.end());
    // Where each segment stands among the sorted entries.
    std::vector<std::size_t> places(entries.size()), next(offsets.begin(), offsets.end() - 1);
    for (std::size_t e = 0; e != entries.size(); ++e) places[next[entries[e].second]++] = e;

    // Segments that share several cells are taken once. Sorting the partners of one segment at a time costs far
    // less than sorting all pairs of all cells.
    std::vector<std::pair<std::size_t, std::size_t>> pairs;
    std::vector<std::size_t> seen(rays.size(), 0), partners;
    for (std::size_t i = 0; i != rays.size(); ++i) {
      partners.clear();
      for (std::size_t k = offsets[i]; k != offsets[i + 1]; ++k) {
        const std::size_t own = places[k];
        // Within a cell the entries rise by index, so those behind are the partners of higher index.
        for (std::size_t e = own + 1; e != entries.size() && entries[e].first == entries[own].first; ++e) {
          const std::size_t j = entries[e].second;
          if (seen[j] == i + 1) continue;
          seen[j] = i + 1;
          partners.push_back(j);
        }
      }
      std::sort(partners.begin(), partners.end());
      for (const std::size_t j : partners) pairs.emplace_back(i, j);
    }
    return pairs;
  }

  // Unit direction from a segment's end into the segment.
  static Point inward(const Ray& ray, Side side) {
    return side == Side::Start ? Point{ray.ny, -ray.nx} : Point{-ray.ny, ray.nx};
  }

  // How a segment reaches p: at one of its ends, or passing through. False when it does not.
  bool attach(const Ray& ray, const Point& p, Side& side, double& cost) const {
    const double gap = static_cast<double>(options_.max_gap), overshoot = static_cast<double>(options_.max_overshoot);
    const double start = ray.beyond(Side::Start, p), end = ray.beyond(Side::End, p);
    side = start > end ? Side::Start : Side::End;
    const double beyond = std::max(start, end);
    if (beyond > gap) return false;
    if (beyond >= -overshoot) {
      cost = std::abs(beyond);
      return true;
    }
    // slightly dearer than an exact end, so that ends find each other first
    side = Side::Through;
    cost = 1;
    return true;
  }

  std::vector<Candidate> findCandidates(const std::vector<Ray>& rays, const std::vector<std::ptrdiff_t>& chains) const {
    const double min_sine = std::sin(static_cast<double>(options_.min_angle) * kPi / 180);
    std::vector<Candidate> ret;
    for (const auto& [i, j] : nearPairs(rays)) {
      const Ray &a = rays[i], &b = rays[j];
      const double sine = a.nx * b.ny - a.ny * b.nx;
      Candidate c{0, Member{i, Side::Start}, Member{j, Side::Start}};
      if (std::abs(sine) >= min_sine) {
        const Point p{(b.ny * a.d - a.ny * b.d) / sine, (a.nx * b.d - b.nx * a.d) / sine};
        double cost_a = 0, cost_b = 0;
        if (!attach(a, p, c.a.side, cost_a) || !attach(b, p, c.b.side, cost_b)) continue;
        c.cost = cost_a + cost_b;
        ret.push_back(c);
      } else if (chains[i] >= 0 && chains[i] == chains[j]) {
        // a shallow bend of one chain: the ends, not the intersection, say where
        double best = std::numeric_limits<double>::max();
        for (Side sa : {Side::Start, Side::End}) {
          for (Side sb : {Side::Start, Side::End}) {
            const Point pa = a.at(sa == Side::Start ? a.begin : a.end), pb = b.at(sb == Side::Start ? b.begin : b.end);
            const Point da = inward(a, sa), db = inward(b, sb);
            const double distance = std::hypot(pa.x - pb.x, pa.y - pb.y);
            if (distance >= best || da.x * db.x + da.y * db.y > 0) continue;
            best = distance;
            c.a.side = sa;
            c.b.side = sb;
          }
        }
        if (best > static_cast<double>(options_.max_gap)) continue;
        c.cost = best;
        ret.push_back(c);
      }
    }
    // Blur rounds a corner off, and the split then puts a short piece across it. Left for last, such a piece
    // cannot keep the two long segments from finding their common point.
    const double short_length = 2 * static_cast<double>(options_.max_gap);
    for (Candidate& c : ret)
      for (const Member& m : {c.a, c.b})
        if (rays[m.line].end - rays[m.line].begin < short_length) c.cost += short_length;
    std::stable_sort(ret.begin(), ret.end(), [](const Candidate& l, const Candidate& r) { return l.cost < r.cost; });
    return ret;
  }

  // Weighted least-squares point of the members' lines and ends.
  Fit solve(const std::vector<Ray>& rays, const Members& members) const {
    const double end_weight = 1 / (static_cast<double>(options_.end_std) * static_cast<double>(options_.end_std));
    Point p = start(rays, members);
    double hxx = 0, hxy = 0, hyy = 0;
    // the weights depend on the position only through the lever arm: two rounds settle them
    for (int round = 0; round != 3; ++round) {
      double bx = 0, by = 0;
      hxx = hxy = hyy = 0;
      for (const Member& m : members) {
        const Ray& ray = rays[m.line];
        const double w = 1 / ray.varianceAt(ray.project(p));
        // everything relative to p, so that large coordinates cost no precision
        const double r = -ray.distance(p);
        hxx += w * ray.nx * ray.nx;
        hxy += w * ray.nx * ray.ny;
        hyy += w * ray.ny * ray.ny;
        bx += w * r * ray.nx;
        by += w * r * ray.ny;
        if (m.side == Side::Through) continue;
        const double tx = ray.ny, ty = -ray.nx;
        const double e = (m.side == Side::Start ? ray.begin : ray.end) - ray.project(p);
        hxx += end_weight * tx * tx;
        hxy += end_weight * tx * ty;
        hyy += end_weight * ty * ty;
        bx += end_weight * e * tx;
        by += end_weight * e * ty;
      }
      const double det = hxx * hyy - hxy * hxy;
      p.x += (hyy * bx - hxy * by) / det;
      p.y += (hxx * by - hxy * bx) / det;
    }
    const double det = hxx * hyy - hxy * hxy;
    return Fit{p, {hyy / det, -hxy / det, hxx / det}};
  }

  static Fit unknown() {
    constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
    constexpr double kInfinity = std::numeric_limits<double>::infinity();
    return Fit{Point{kNan, kNan}, {kInfinity, 0, kInfinity}};
  }

  static Point start(const std::vector<Ray>& rays, const Members& members) {
    Point sum{0, 0};
    double count = 0;
    for (const Member& m : members) {
      if (m.side == Side::Through) continue;
      const Ray& ray = rays[m.line];
      const Point p = ray.at(m.side == Side::Start ? ray.begin : ray.end);
      sum.x += p.x;
      sum.y += p.y;
      count += 1;
    }
    if (count > 0) return Point{sum.x / count, sum.y / count};
    // two crossing lines: their intersection
    const Ray &a = rays[members[0].line], &b = rays[members[1].line];
    const double sine = a.nx * b.ny - a.ny * b.nx;
    return Point{(b.ny * a.d - a.ny * b.d) / sine, (a.nx * b.d - b.nx * a.d) / sine};
  }

  // Whether p lies on every member's line and where the member claims to meet it.
  bool consistent(const std::vector<Ray>& rays, const Members& members, const Point& p) const {
    return std::all_of(members.begin(), members.end(), [&](const Member& m) {
      const Ray& ray = rays[m.line];
      if (!(std::abs(ray.distance(p)) <= static_cast<double>(options_.max_distance))) return false;
      if (m.side == Side::Through) return ray.beyond(Side::Start, p) <= 0 && ray.beyond(Side::End, p) <= 0;
      const double beyond = ray.beyond(m.side, p);
      return beyond <= static_cast<double>(options_.max_gap) + 1 &&
             beyond >= -static_cast<double>(options_.max_overshoot) - 1;
    });
  }

  // Whether a segment lies wholly within reach of the point, and so says nothing about a third branch.
  bool isInside(const Ray& ray, const Point& p) const {
    const double gap = static_cast<double>(options_.max_gap);
    return std::abs(ray.project(p) - ray.begin) <= gap && std::abs(ray.project(p) - ray.end) <= gap;
  }

  // Adds the members to the cluster if one point still explains them all.
  bool join(const std::vector<Ray>& rays, Cluster& cluster, const Members& members) const {
    Members all = cluster.members;
    for (const Member& m : members) {
      const auto same = std::find_if(all.begin(), all.end(), [&](const Member& o) { return o.line == m.line; });
      if (same == all.end())
        all.push_back(m);
      else if (!(*same == m))
        return false;
    }
    if (all.size() < 2) return false;
    const Point p = solve(rays, all).position;
    if (!consistent(rays, all, p)) return false;
    if (all.size() > 2 &&
        std::any_of(all.begin(), all.end(), [&](const Member& m) { return isInside(rays[m.line], p); }))
      return false;
    cluster.members = std::move(all);
    cluster.position = p;
    return true;
  }

  std::vector<Cluster> findClusters(const std::vector<Ray>& rays, const std::vector<std::ptrdiff_t>& chains) const {
    constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();
    std::vector<Cluster> clusters;
    std::vector<std::size_t> owner(rays.size() * 2, kNone);  // the cluster of each segment end
    const auto slot = [](const Member& m) { return m.line * 2 + (m.side == Side::End ? 1 : 0); };
    const auto claim = [&](std::size_t cluster) {
      for (const Member& m : clusters[cluster].members)
        if (m.side != Side::Through) owner[slot(m)] = cluster;
    };

    for (const Candidate& c : findCandidates(rays, chains)) {
      const std::size_t a = c.a.side == Side::Through ? kNone : owner[slot(c.a)];
      const std::size_t b = c.b.side == Side::Through ? kNone : owner[slot(c.b)];
      if (a == kNone && b == kNone) {
        Cluster fresh;
        if (!join(rays, fresh, Members{c.a, c.b})) continue;
        clusters.push_back(std::move(fresh));
        claim(clusters.size() - 1);
      } else if (a == kNone || b == kNone) {
        const std::size_t target = a == kNone ? b : a;
        if (join(rays, clusters[target], Members{a == kNone ? c.a : c.b})) claim(target);
      } else if (a != b && join(rays, clusters[a], clusters[b].members)) {
        clusters[b].members.clear();
        claim(a);
      }
    }
    mergeNeighbors(rays, clusters);
    std::erase_if(clusters, [](const Cluster& c) { return c.members.size() < 2; });
    return clusters;
  }

  // Joins clusters that found the same point from different sides, such as the
  // two stems of a crossing whose bar is one segment.
  void mergeNeighbors(const std::vector<Ray>& rays, std::vector<Cluster>& clusters) const {
    const double radius = static_cast<double>(options_.max_gap);
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i != clusters.size(); ++i)
      if (!clusters[i].members.empty()) order.push_back(i);
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
      return std::pair(clusters[a].position.x, a) < std::pair(clusters[b].position.x, b);
    });
    std::vector<std::pair<double, std::pair<std::size_t, std::size_t>>> near;
    for (std::size_t i = 0; i != order.size(); ++i) {
      const Point& p = clusters[order[i]].position;
      for (std::size_t j = i + 1; j != order.size(); ++j) {
        const Point& q = clusters[order[j]].position;
        if (q.x - p.x > radius) break;
        // the clusters near in x lie all over the image's height, and most are too far in y
        if (std::abs(q.y - p.y) > radius) continue;
        const double distance = std::hypot(q.x - p.x, q.y - p.y);
        if (distance <= radius) near.push_back({distance, {order[i], order[j]}});
      }
    }
    std::sort(near.begin(), near.end());
    std::vector<std::size_t> root(clusters.size());
    for (std::size_t i = 0; i != root.size(); ++i) root[i] = i;
    const auto find = [&](std::size_t i) {
      while (root[i] != i) i = root[i];
      return i;
    };
    for (const auto& [distance, pair] : near) {
      const std::size_t a = find(pair.first), b = find(pair.second);
      if (a == b || !join(rays, clusters[a], clusters[b].members)) continue;
      clusters[b].members.clear();
      root[b] = a;
    }
  }

  static std::vector<Branch> branches(const std::vector<Ray>& rays, const Members& members) {
    std::vector<Branch> ret;
    for (std::size_t i = 0; i != members.size(); ++i) {
      const Ray& ray = rays[members[i].line];
      if (members[i].side != Side::End) ret.push_back(Branch{i, ray.ny, -ray.nx});
      if (members[i].side != Side::Start) ret.push_back(Branch{i, -ray.ny, ray.nx});
    }
    return ret;
  }

  // Pairs of branches that continue each other in a straight line.
  std::vector<std::pair<std::size_t, std::size_t>> straightPairs(const std::vector<Branch>& all) const {
    const double limit = -std::cos(static_cast<double>(options_.straight_tolerance) * kPi / 180);
    std::vector<std::pair<double, std::pair<std::size_t, std::size_t>>> found;
    for (std::size_t i = 0; i != all.size(); ++i)
      for (std::size_t j = i + 1; j != all.size(); ++j) {
        const double cosine = all[i].dx * all[j].dx + all[i].dy * all[j].dy;
        if (cosine <= limit) found.push_back({cosine, {i, j}});
      }
    std::sort(found.begin(), found.end());
    std::vector<char> used(all.size(), 0);
    std::vector<std::pair<std::size_t, std::size_t>> ret;
    for (const auto& [cosine, pair] : found) {
      if (used[pair.first] || used[pair.second]) continue;
      used[pair.first] = used[pair.second] = 1;
      ret.push_back(pair);
    }
    return ret;
  }

  static LineNodeType classify(const Members& members,
                               const std::vector<std::ptrdiff_t>& chains,
                               std::size_t branch_count,
                               std::size_t straight_count) {
    switch (branch_count) {
      case 1:
        return LineNodeType::Endpoint;
      case 2: {
        const std::ptrdiff_t chain = chains[members[0].line];
        return chain >= 0 && chain == chains[members[1].line] ? LineNodeType::Corner : LineNodeType::L;
      }
      case 3:
        return straight_count > 0 ? LineNodeType::T : LineNodeType::Y;
      case 4:
        return straight_count == 2 ? LineNodeType::X : LineNodeType::Multi;
      default:
        return LineNodeType::Multi;
    }
  }

  // Mean gradient along each segment's normal, signed. Not by lsfm::Mean, which reads outside the image for a
  // segment that lies wholly outside it.
  static std::vector<double> signedContrast(const std::vector<Ray>& rays, const cv::Mat& gx, const cv::Mat& gy) {
    std::vector<double> ret(rays.size(), 0);
    if (gx.empty()) return ret;
    for (std::size_t i = 0; i != rays.size(); ++i) {
      const Ray& ray = rays[i];
      if (!ray.usable()) continue;
      double sum = 0, count = 0;
      // NOLINTNEXTLINE(clang-analyzer-security.FloatLoopCounter): the samples lie at a distance, not at an index.
      for (double s = ray.begin; s <= ray.end; s += 1) {
        const Point p = ray.at(s);
        const int x = cvRound(p.x), y = cvRound(p.y);
        if (x < 0 || y < 0 || x >= gx.cols || y >= gx.rows) continue;
        sum += static_cast<double>(gx.at<float>(y, x)) * ray.nx + static_cast<double>(gy.at<float>(y, x)) * ray.ny;
        count += 1;
      }
      if (count > 0) ret[i] = sum / count;
    }
    return ret;
  }

  // log10 of the chance that random gradients support a branch as well as the image does.
  double branchChance(const Ray& ray,
                      const Member& member,
                      const Branch& branch,
                      const Point& p,
                      double contrast,
                      const cv::Mat& gx,
                      const cv::Mat& gy) const {
    int length = options_.branch_length;
    // the gap is what needs evidence, so it must not be a minority of the test
    if (member.side != Side::Through)
      length = std::max(length, static_cast<int>(std::ceil(ray.beyond(member.side, p))) + 2);
    const double sign = contrast < 0 ? -1 : 1;
    const double min_cosine = std::cos(kAlignedShare * kPi);
    int tested = 0, aligned = 0;
    for (int s = 1; s <= length; ++s) {
      for (int w = -1; w <= 1; ++w) {
        const int x = cvRound(p.x + s * branch.dx + w * ray.nx), y = cvRound(p.y + s * branch.dy + w * ray.ny);
        if (x < 0 || y < 0 || x >= gx.cols || y >= gx.rows) continue;
        ++tested;
        const double dx = static_cast<double>(gx.at<float>(y, x)), dy = static_cast<double>(gy.at<float>(y, x));
        // not std::hypot: the gradients are floats, so the squares cannot overflow, and this is far faster
        const double norm = std::sqrt(dx * dx + dy * dy);
        if (norm > 0 && sign * (dx * ray.nx + dy * ray.ny) >= min_cosine * norm) ++aligned;
      }
    }
    return -NfaBinom<float, double, Vec2i>::log_nfaNT(tested, aligned, kAlignedShare, 0.0);
  }

  // Tests a cluster and drops its weakest branch until the rest is meaningful.
  void validate(const std::vector<Ray>& rays,
                const std::vector<std::ptrdiff_t>& chains,
                const std::vector<double>& contrast,
                const cv::Mat& gx,
                const cv::Mat& gy,
                Cluster& cluster) const {
    while (cluster.members.size() > 1) {
      // where a frame cuts an edge off, the ends of its two sides may point to a corner outside
      if (options_.validate && !(cluster.position.x >= 0 && cluster.position.y >= 0 &&
                                 cluster.position.x <= gx.cols - 1 && cluster.position.y <= gx.rows - 1))
        break;
      const std::vector<Branch> all = branches(rays, cluster.members);
      double worst = -std::numeric_limits<double>::max();
      std::size_t weakest = 0;
      for (const Branch& b : all) {
        const Member& m = cluster.members[b.member];
        const double chance = branchChance(rays[m.line], m, b, cluster.position, contrast[m.line], gx, gy);
        if (chance <= worst) continue;
        worst = chance;
        weakest = b.member;
      }
      const auto count = static_cast<double>(all.size());
      // positions times the ways to choose the branches' directions, with repetition
      const double tests =
          std::log10(static_cast<double>(gx.cols) * static_cast<double>(gx.rows)) +
          (std::lgamma(kDirections + count) - std::lgamma(kDirections) - std::lgamma(count + 1)) / std::log(10.0);
      cluster.log_nfa = -(tests + count * worst);
      cluster.validated = cluster.log_nfa >= static_cast<double>(options_.log_eps);
      if (cluster.validated || !options_.validate) return;
      cluster.members.erase(cluster.members.begin() + static_cast<std::ptrdiff_t>(weakest));
      if (cluster.members.size() < 2) break;
      cluster.position = solve(rays, cluster.members).position;
      if (!consistent(rays, cluster.members, cluster.position)) break;
      if (!isMeeting(rays, chains, cluster.members)) break;
    }
    cluster.members.clear();
  }

  // Whether two members' lines meet at min_angle or more, and so fix a point.
  bool fixesPoint(const std::vector<Ray>& rays, const Members& members) const {
    const double min_sine = std::sin(static_cast<double>(options_.min_angle) * kPi / 180);
    for (std::size_t i = 0; i != members.size(); ++i)
      for (std::size_t j = i + 1; j != members.size(); ++j) {
        const Ray &a = rays[members[i].line], &b = rays[members[j].line];
        if (std::abs(a.nx * b.ny - a.ny * b.nx) >= min_sine) return true;
      }
    return false;
  }

  // Whether the members left after a drop would have been joined without it. In-line pieces that only the
  // dropped segment connected are no junction; two successive ends of one chain are a bend.
  bool isMeeting(const std::vector<Ray>& rays,
                 const std::vector<std::ptrdiff_t>& chains,
                 const Members& members) const {
    if (fixesPoint(rays, members)) return true;
    const Member &a = members[0], &b = members[1];
    if (members.size() != 2 || a.side == Side::Through || b.side == Side::Through) return false;
    const Point da = inward(rays[a.line], a.side), db = inward(rays[b.line], b.side);
    return chains[a.line] >= 0 && chains[a.line] == chains[b.line] && da.x * db.x + da.y * db.y < 0;
  }

  static cv::Mat toFloat(const cv::Mat& gradient) {
    if (gradient.channels() != 1) throw std::invalid_argument("line graph: a gradient must have one channel");
    if (gradient.empty() || gradient.type() == CV_32FC1) return gradient;
    cv::Mat ret;
    gradient.convertTo(ret, CV_32F);
    return ret;
  }

  LineGraph<FT> assemble(const SegmentVector& segments,
                         const std::vector<LineUncertainty<FT>>& uncertainties,
                         const std::vector<std::ptrdiff_t>& chains,
                         const cv::Mat& gradient_x,
                         const cv::Mat& gradient_y) const {
    if (gradient_x.size() != gradient_y.size())
      throw std::invalid_argument("line graph: the gradients must have the same size");
    const cv::Mat gx = toFloat(gradient_x), gy = toFloat(gradient_y);
    const std::vector<Ray> rays = toRays(segments, uncertainties);
    const std::vector<double> contrast = signedContrast(rays, gx, gy);

    std::vector<Cluster> clusters = findClusters(rays, chains);
    if (!gx.empty()) {
      for (Cluster& c : clusters) validate(rays, chains, contrast, gx, gy, c);
      std::erase_if(clusters, [](const Cluster& c) { return c.members.empty(); });
    }
    // reading order, so that equal input gives an equal graph whatever the search met first
    std::sort(clusters.begin(), clusters.end(), [](const Cluster& a, const Cluster& b) {
      return std::pair(a.position.y, a.position.x) < std::pair(b.position.y, b.position.x);
    });

    std::vector<char> taken(rays.size() * 2, 0);
    for (const Cluster& c : clusters)
      for (const Member& m : c.members)
        if (m.side != Side::Through) taken[m.line * 2 + (m.side == Side::End ? 1 : 0)] = 1;
    for (std::size_t i = 0; i != rays.size(); ++i) {
      for (Side side : {Side::Start, Side::End}) {
        if (taken[i * 2 + (side == Side::End ? 1 : 0)]) continue;
        Cluster endpoint;
        endpoint.members.push_back(Member{i, side});
        clusters.push_back(std::move(endpoint));
      }
    }
    return emit(rays, uncertainties, chains, contrast, clusters);
  }

  LineGraph<FT> emit(const std::vector<Ray>& rays,
                     const std::vector<LineUncertainty<FT>>& uncertainties,
                     const std::vector<std::ptrdiff_t>& chains,
                     const std::vector<double>& contrast,
                     const std::vector<Cluster>& clusters) const {
    std::vector<LineEdge<FT>> edges(rays.size());
    // whether the edge runs from its ray's end to its begin; without contrast it runs as the segment does
    std::vector<bool> backward(rays.size());
    for (std::size_t i = 0; i != edges.size(); ++i) {
      backward[i] = contrast[i] < 0 || (!(contrast[i] > 0) && rays[i].swapped);
      edges[i].chain = chains[i];
      edges[i].reversed = backward[i] != rays[i].swapped;
      edges[i].contrast = static_cast<FT>(std::abs(contrast[i]));
      edges[i].uncertainty = uncertainties[i];
    }

    std::vector<LineNode<FT>> nodes;
    std::vector<LineIncidence<FT>> incidences;
    nodes.reserve(clusters.size());
    for (const Cluster& c : clusters) {
      const Fit fit = rays[c.members[0].line].usable() ? solve(rays, c.members) : unknown();
      const std::vector<Branch> all = branches(rays, c.members);
      const auto straight = straightPairs(all);
      LineNode<FT> node;
      node.type = classify(c.members, chains, all.size(), straight.size());
      if (all.size() == 2 && !fixesPoint(rays, c.members)) node.type = LineNodeType::Bend;
      node.position = Vec2<FT>(static_cast<FT>(fit.position.x), static_cast<FT>(fit.position.y));
      for (std::size_t k = 0; k != 3; ++k) node.covariance[k] = static_cast<FT>(fit.covariance[k]);
      node.log_nfa = static_cast<FT>(c.log_nfa);
      node.validated = c.validated;
      node.occlusion = node.type == LineNodeType::T;
      node.first = incidences.size();
      node.count = c.members.size();
      for (const Member& m : c.members) {
        const Ray& ray = rays[m.line];
        LineEdge<FT>& edge = edges[m.line];
        LineIncidence<FT> incidence;
        incidence.line = m.line;
        incidence.role = LineNodeRole::Through;
        if (m.side != Side::Through) {
          const bool starts = (m.side == Side::Start) != backward[m.line];
          incidence.role = starts ? LineNodeRole::Start : LineNodeRole::End;
          (starts ? edge.start : edge.end) = nodes.size();
        }
        const double s = ray.project(fit.position);
        incidence.position = static_cast<FT>(backward[m.line] ? ray.end - s : s - ray.begin);
        incidence.distance = static_cast<FT>(ray.distance(fit.position));
        incidences.push_back(incidence);
      }
      for (const auto& [i, j] : straight) {
        const std::size_t a = all[i].member, b = all[j].member;
        const LineIncidence<FT>&ia = incidences[node.first + a], &ib = incidences[node.first + b];
        if (node.type == LineNodeType::T) edges[ia.line].occluder = edges[ib.line].occluder = true;
        // consistent edges run on through the node: one ends where the other starts
        if (a != b && contrast[ia.line] != 0 && contrast[ib.line] != 0 && ia.role == ib.role)
          edges[ia.line].contrast_reversal = edges[ib.line].contrast_reversal = true;
      }
      nodes.push_back(node);
    }
    return LineGraph<FT>(std::move(nodes), std::move(edges), std::move(incidences));
  }
};

}  // namespace lsfm
