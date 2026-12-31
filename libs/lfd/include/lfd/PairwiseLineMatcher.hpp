//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file PairwiseLineMatcher.hpp
/// @brief Line matching by the geometry of line pairs.
/// Implements the graph matching described by L. Zhang and R. Koch, "An efficient and robust line
/// segment matching approach based on LBD descriptor and pairwise geometric consistency", Journal
/// of Visual Communication and Image Representation 24(7), 2013. The spectral technique it uses is
/// from M. Leordeanu and M. Hebert, "A spectral technique for correspondence problems using
/// pairwise constraints", ICCV 2005.

#pragma once

#include <geometry/line.hpp>
#include <lfd/FeatureFilter.hpp>

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <numeric>
#include <vector>

namespace lsfm {

/// @brief Selects the matches whose lines are arranged alike in both images.
/// Every candidate is a node of a graph. An edge connects two candidates if their two lines in the
/// left image are arranged as their two lines in the right image, and its weight tells how well
/// geometry and descriptors agree. The candidates of the largest consistent group have the largest
/// entries in the principal eigenvector of the graph's adjacency matrix. They are taken in that
/// order, each line at most once, and each match only if it lies on the same side of the matches
/// taken before it in both images.
///
/// Only lines of the same image are compared with each other, so the images may be shifted, turned
/// and scaled against each other. A candidate needs others to agree with: a single one never
/// becomes a match. Time and memory grow with the square of the number of candidates, so reduce them
/// first, for example with a FeatureFilter or with the nearest neighbors of FmBruteForce.
/// @tparam FT Float type for computations
/// @tparam DT Descriptor type with a method `FT distance(const DT&) const`
template <class FT, class DT>
class PairwiseLineMatcher {
 public:
  /// @brief Float type used.
  typedef FT float_type;
  /// @brief Descriptor type.
  typedef DT descriptor_type;
  /// @brief Geometric element type.
  typedef LineSegment<FT> geometric_type;

  /// @brief Match lines by one list of candidates.
  /// @tparam GV Vector type of the lines
  /// @tparam DV Vector type of the descriptors
  /// @param left Lines of the left image.
  /// @param right Lines of the right image.
  /// @param qDsc Descriptors of the left lines.
  /// @param mDsc Descriptors of the right lines.
  /// @param candidates Pairs to choose from. A distance that is still the largest value of FT is computed from the
  /// descriptors and stored. Masked pairs are skipped.
  /// @param result The matches, the most consistent one first.
  /// @throws std::out_of_range if a candidate names a line or descriptor that does not exist.
  template <class GV, class DV>
  void match1D(const GV& left,
               const GV& right,
               const DV& qDsc,
               const DV& mDsc,
               std::vector<DescriptorMatch<FT>>& candidates,
               std::vector<DescriptorMatch<FT>>& result) const {
    std::vector<Node> nodes;
    addNodes(left, right, qDsc, mDsc, candidates, nodes);
    result = select(nodes);
  }

  /// @brief Match lines by a list of candidates per left line.
  /// @tparam GV Vector type of the lines
  /// @tparam DV Vector type of the descriptors
  /// @param left Lines of the left image.
  /// @param right Lines of the right image.
  /// @param qDsc Descriptors of the left lines.
  /// @param mDsc Descriptors of the right lines.
  /// @param candidates Lists of pairs to choose from. A distance that is still the largest value of FT is computed from
  /// the descriptors and stored. Masked pairs are skipped.
  /// @param result The matches, the most consistent one first.
  /// @throws std::out_of_range if a candidate names a line or descriptor that does not exist.
  template <class GV, class DV>
  void match2D(const GV& left,
               const GV& right,
               const DV& qDsc,
               const DV& mDsc,
               std::vector<std::vector<DescriptorMatch<FT>>>& candidates,
               std::vector<DescriptorMatch<FT>>& result) const {
    std::vector<Node> nodes;
    for (std::vector<DescriptorMatch<FT>>& list : candidates) addNodes(left, right, qDsc, mDsc, list, nodes);
    result = select(nodes);
  }

 private:
  static constexpr FT maxDescriptorDistance = static_cast<FT>(0.35);
  static constexpr FT maxAngleDifference = std::numbers::pi_v<FT> / 4;
  static constexpr FT maxIntersectionDifference = static_cast<FT>(1);  ///< @brief In lengths of the line.
  static constexpr FT maxProjectionDifference = static_cast<FT>(1);    ///< @brief In lengths of the line.
  static constexpr FT minScore = static_cast<FT>(0.1);                 ///< @brief Relative to the mean score.

  /// @brief The sine of 5 degrees. The intersection of two lines closer to parallel moves far with every small error of
  /// their directions.
  static constexpr FT minSine = static_cast<FT>(0.0872);
  /// @brief Lines closer than this many pixels to another one have no reliable side.
  static constexpr FT sideTolerance = static_cast<FT>(2);
  /// @brief Growth of that tolerance beyond the ends of a line, per length of the line: a small error of its direction
  /// moves the extended line further the longer it is extended.
  static constexpr FT sideToleranceGrowth = static_cast<FT>(0.5);
  /// @brief Number of candidates compared at once.
  static constexpr int blockSize = 16;

  /// @brief One value for each candidate of a block. Eigen computes with it in SIMD code at every optimization level.
  typedef Eigen::Array<FT, blockSize, 1> Block;
  /// @brief One value for each candidate.
  typedef Eigen::Array<FT, Eigen::Dynamic, 1> Column;

  /// @brief A line as the rules need it.
  struct Shape {
    /// @brief Take the values of a line segment.
    /// @param l The line segment.
    explicit Shape(const geometric_type& l)
        : start(l.startPoint()), end(l.endPoint()), direction(l.direction()), angle(l.angle()), length(l.length()) {}

    /// @brief Check if the line can be compared with others.
    /// @return True if it has a direction and a finite position.
    bool valid() const {
      return length > 0 && std::isfinite(length) && std::isfinite(angle) && std::isfinite(start.x()) &&
             std::isfinite(start.y()) && std::isfinite(end.x()) && std::isfinite(end.y());
    }

    /// @brief Get the distance of a point to the infinite line.
    /// @param p The point.
    /// @return The distance in pixels, negative on one side of the line.
    FT distance(const Vec2<FT>& p) const { return cross(direction, p - start); }

    Vec2<FT> start;      ///< @brief Start point.
    Vec2<FT> end;        ///< @brief End point.
    Vec2<FT> direction;  ///< @brief Unit vector from start to end.
    FT angle;            ///< @brief Direction in radians.
    FT length;           ///< @brief Length in pixels.
  };

  /// @brief A candidate that may become a match.
  struct Node {
    DescriptorMatch<FT> match;  ///< @brief The candidate.
    Shape left;                 ///< @brief Its line in the left image.
    Shape right;                ///< @brief Its line in the right image.
  };

  /// @brief A consistent partner of a candidate.
  struct Edge {
    std::uint32_t node;  ///< @brief Index of the partner.
    FT weight;           ///< @brief How well the two agree, from 0 to 5.
  };

  /// @brief The consistent pairs of candidates, each stored once, at the one with the smaller index.
  struct Graph {
    std::vector<std::size_t> first{0};  ///< @brief Index of each candidate's first edge, and the number of edges.
    std::vector<Edge> edges{};          ///< @brief The edges of all candidates, one candidate after the other.
  };

  /// @brief The candidates' lines in one image, one list per value.
  struct ShapeColumns {
    /// @brief Create the lists.
    /// @param size Number of lines.
    explicit ShapeColumns(Eigen::Index size)
        : startX(size), startY(size), endX(size), endY(size), directionX(size), directionY(size), inverseLength(size) {}

    /// @brief Store a line.
    /// @param i Index of the line.
    /// @param s The line.
    void set(Eigen::Index i, const Shape& s) {
      startX[i] = s.start.x();
      startY[i] = s.start.y();
      endX[i] = s.end.x();
      endY[i] = s.end.y();
      directionX[i] = s.direction.x();
      directionY[i] = s.direction.y();
      inverseLength[i] = 1 / s.length;
    }

    Column startX;         ///< @brief Start points.
    Column startY;         ///< @brief Start points.
    Column endX;           ///< @brief End points.
    Column endY;           ///< @brief End points.
    Column directionX;     ///< @brief Unit vectors from start to end.
    Column directionY;     ///< @brief Unit vectors from start to end.
    Column inverseLength;  ///< @brief One divided by the length.
  };

  /// @brief The candidates, one list per value, so that several can be compared at once.
  struct Columns {
    /// @brief Rearrange the candidates.
    /// @param nodes The candidates, at least one. The lists are filled up to full blocks with copies of the last one.
    explicit Columns(const std::vector<Node>& nodes)
        : Columns(nodes, (static_cast<Eigen::Index>(nodes.size()) + blockSize - 1) / blockSize * blockSize) {}

    Column turn;         ///< @brief Angle of the left line minus angle of the right line, from -pi to pi.
    Column distance;     ///< @brief Descriptor distance relative to the largest allowed one.
    ShapeColumns left;   ///< @brief The lines in the left image.
    ShapeColumns right;  ///< @brief The lines in the right image.

   private:
    Columns(const std::vector<Node>& nodes, Eigen::Index size) : turn(size), distance(size), left(size), right(size) {
      for (Eigen::Index i = 0; i != size; ++i) {
        const Node& n = nodes[std::min(static_cast<std::size_t>(i), nodes.size() - 1)];
        turn[i] = std::remainder(n.left.angle - n.right.angle, 2 * std::numbers::pi_v<FT>);
        distance[i] = n.match.distance / maxDescriptorDistance;
        left.set(i, n.left);
        right.set(i, n.right);
      }
    }
  };

  /// @brief How a line and a block of lines of the same image lie to each other.
  struct Arrangement {
    /// @brief Compare a line with a block of lines.
    /// @param s The lines of the image.
    /// @param a Index of the line.
    /// @param from Index of the first line of the block.
    Arrangement(const ShapeColumns& s, Eigen::Index a, Eigen::Index from)
        : projectionA(), projectionB(), crossingA(), crossingB(), sine() {
      const auto block = [from](const Column& c) { return c.template segment<blockSize>(from); };
      const FT directionX = s.directionX[a], directionY = s.directionY[a];
      const Block x = block(s.startX) - s.startX[a], y = block(s.startY) - s.startY[a];
      const Block startToB = x * block(s.directionY) - y * block(s.directionX);
      const Block endToB =
          (block(s.startX) - s.endX[a]) * block(s.directionY) - (block(s.startY) - s.endY[a]) * block(s.directionX);
      const Block startToA = directionX * y - directionY * x;
      const Block endToA = directionX * (block(s.endY) - s.startY[a]) - directionY * (block(s.endX) - s.startX[a]);
      const Block signedSine = directionX * block(s.directionY) - directionY * block(s.directionX);
      sine = signedSine.abs();
      // one divided by the sine, but finite for parallel lines, whose result is not used
      const Block inverseSine = signedSine / signedSine.square().max(minSine * minSine);
      projectionA = (startToB.abs() + endToB.abs()) * s.inverseLength[a];
      projectionB = (startToA.abs() + endToA.abs()) * block(s.inverseLength);
      crossingA = startToB * inverseSine * s.inverseLength[a];
      crossingB = -startToA * inverseSine * block(s.inverseLength);
    }

    Block projectionA;  ///< @brief Sum of the distances of the line's ends to the other one, in lengths of the line.
    Block projectionB;  ///< @brief The same for the ends of the block's lines.
    Block crossingA;    ///< @brief Position of the crossing point on the line, in lengths of the line.
    Block crossingB;    ///< @brief The same on the block's lines.
    Block sine;         ///< @brief Sine of the angle between the lines, without the sign.
  };

  /// @brief Get the z component of the cross product.
  /// @param a The first vector.
  /// @param b The second vector.
  /// @return For unit vectors the sine of the angle from a to b.
  static FT cross(const Vec2<FT>& a, const Vec2<FT>& b) { return a.x() * b.y() - a.y() * b.x(); }

  /// @brief Compute missing distances and collect the candidates that can be consistent with others.
  /// @tparam GV Vector type of the lines
  /// @tparam DV Vector type of the descriptors
  /// @param left Lines of the left image.
  /// @param right Lines of the right image.
  /// @param qDsc Descriptors of the left lines.
  /// @param mDsc Descriptors of the right lines.
  /// @param candidates The candidates, which get their missing distances.
  /// @param nodes The list to add the usable candidates to.
  template <class GV, class DV>
  static void addNodes(const GV& left,
                       const GV& right,
                       const DV& qDsc,
                       const DV& mDsc,
                       std::vector<DescriptorMatch<FT>>& candidates,
                       std::vector<Node>& nodes) {
    for (DescriptorMatch<FT>& c : candidates) {
      if (c.filterState == FS_MASKED) continue;
      const std::size_t q = static_cast<std::size_t>(c.queryIdx), m = static_cast<std::size_t>(c.matchIdx);
      if (c.distance == std::numeric_limits<FT>::max()) c.distance = qDsc.at(q).distance(mDsc.at(m));
      // written so that a distance that is not a number is refused as well
      if (!(c.distance <= maxDescriptorDistance)) continue;
      const Node node{c, Shape(left.at(q)), Shape(right.at(m))};
      if (node.left.valid() && node.right.valid()) nodes.push_back(node);
    }
  }

  /// @brief Compare the arrangement of a candidate's lines and those of a block of candidates in both images.
  /// @param c The candidates.
  /// @param a Index of the candidate.
  /// @param from Index of the first candidate of the block.
  /// @param worst The largest of the differences, each relative to the largest allowed one. Candidates with more than 1
  /// contradict each other.
  /// @return How well the candidates agree, from 0 to 5, for the ones that do not contradict each other.
  static Block consistency(const Columns& c, Eigen::Index a, Eigen::Index from, Block& worst) {
    const Arrangement left(c.left, a, from), right(c.right, a, from);

    // both turns lie between -pi and pi, so the way around the other side of the circle is the only other one
    const Block turn = (c.turn.template segment<blockSize>(from) - c.turn[a]).abs();
    const Block angle = turn.min(2 * std::numbers::pi_v<FT> - turn).abs() / maxAngleDifference;

    // Of the two lines, the one that fits better counts: the other one may be found only in part.
    const Block projection =
        (left.projectionA - right.projectionA).abs().min((left.projectionB - right.projectionB).abs()) /
        maxProjectionDifference;
    const Block crossing = (left.crossingA - right.crossingA).abs().min((left.crossingB - right.crossingB).abs()) /
                           maxIntersectionDifference;
    // The crossing of nearly parallel lines says nothing, so it counts as the largest allowed difference: parallel is 1
    // for them and 0 for all others. Eigen has no SIMD code for a selection by a condition.
    const Block parallel =
        ((minSine - left.sine.min(right.sine)) / std::numeric_limits<FT>::min()).max(FT(0)).min(FT(1));
    const Block intersection = crossing * (1 - parallel) + parallel;

    worst = angle.max(projection).max(intersection);
    return 5 - angle - projection - intersection - c.distance[a] - c.distance.template segment<blockSize>(from);
  }

  /// @brief Build the graph of consistent candidates.
  /// @param nodes The candidates.
  /// @return The edges per candidate.
  static Graph buildGraph(const std::vector<Node>& nodes) {
    Graph graph;
    graph.first.reserve(nodes.size() + 1);
    if (nodes.empty()) return graph;
    const Columns columns(nodes);
    const Eigen::Index size = static_cast<Eigen::Index>(nodes.size());
    for (Eigen::Index i = 0; i != size; ++i) {
      const DescriptorMatch<FT>& a = nodes[static_cast<std::size_t>(i)].match;
      for (Eigen::Index from = (i + 1) / blockSize * blockSize; from < size; from += blockSize) {
        Block worst;
        const Block weights = consistency(columns, i, from, worst);
        if (!(worst.minCoeff() <= 1)) continue;
        const Eigen::Index end = std::min<Eigen::Index>(from + blockSize, size);
        for (Eigen::Index j = std::max(from, i + 1); j < end; ++j) {
          if (!(worst[j - from] <= 1) || !(weights[j - from] > 0)) continue;
          const DescriptorMatch<FT>& b = nodes[static_cast<std::size_t>(j)].match;
          if (a.queryIdx == b.queryIdx || a.matchIdx == b.matchIdx) continue;
          graph.edges.push_back(Edge{static_cast<std::uint32_t>(j), weights[j - from]});
        }
      }
      graph.first.push_back(graph.edges.size());
    }
    return graph;
  }

  /// @brief Get the principal eigenvector of the graph's adjacency matrix by power iteration.
  /// @param graph The edges per candidate.
  /// @return One score per candidate, all zero if no two candidates are consistent.
  static std::vector<double> principalEigenvector(const Graph& graph) {
    static constexpr int maxIterations = 100;
    static constexpr double tolerance = 1e-6;
    const std::size_t size = graph.first.size() - 1;
    if (size == 0) return {};
    // No weight is negative, so neither is an entry of the vector sought, and this start is never orthogonal to it.
    std::vector<double> x(size, 1 / std::sqrt(static_cast<double>(size)));
    std::vector<double> y(size);
    for (int iteration = 0; iteration != maxIterations; ++iteration) {
      std::fill(y.begin(), y.end(), 0.0);
      for (std::size_t i = 0; i != size; ++i) {
        const double own = x[i];
        double sum = 0;
        for (std::size_t k = graph.first[i]; k != graph.first[i + 1]; ++k) {
          const Edge& e = graph.edges[k];
          sum += static_cast<double>(e.weight) * x[e.node];
          y[e.node] += static_cast<double>(e.weight) * own;
        }
        y[i] += sum;
      }
      const double value = std::sqrt(std::inner_product(y.begin(), y.end(), y.begin(), 0.0));
      if (!(value > 0)) return y;
      // A bipartite graph has the negative of its largest eigenvalue too, and x would alternate between two vectors.
      // A part of the previous x, as from a matrix with a larger diagonal, prevents that.
      for (std::size_t i = 0; i != y.size(); ++i) y[i] += value / 4 * x[i];
      const double norm = std::sqrt(std::inner_product(y.begin(), y.end(), y.begin(), 0.0));
      double change = 0;
      for (std::size_t i = 0; i != y.size(); ++i) {
        const double next = y[i] / norm;
        change += (next - x[i]) * (next - x[i]);
        x[i] = next;
      }
      if (change < tolerance * tolerance) break;
    }
    return x;
  }

  /// @brief Get the error to expect of a point's distance to a line.
  /// @param line The line.
  /// @param p The point.
  /// @return The tolerance in pixels, larger for a point beyond the ends of the line.
  static FT tolerance(const Shape& line, const Vec2<FT>& p) {
    const FT along = line.direction.dot(p - line.start);
    const FT beyond = std::max(std::max(-along, along - line.length), FT(0));
    return sideTolerance * (1 + sideToleranceGrowth * beyond / line.length);
  }

  /// @brief Tell on which side of a line another one lies.
  /// @param line The line with the sides.
  /// @param other The line whose side is asked for.
  /// @return 1 or -1, or 0 if it is close to the line, possibly beyond its ends, or crosses it.
  static int side(const Shape& line, const Shape& other) {
    const FT s = line.distance(other.start), e = line.distance(other.end);
    // the tolerance is never smaller than this, and most lines that fail do so here
    if (std::min(std::abs(s), std::abs(e)) <= sideTolerance || (s > 0) != (e > 0)) return 0;
    if (std::abs(s) <= tolerance(line, other.start) || std::abs(e) <= tolerance(line, other.end)) return 0;
    return s > 0 ? 1 : -1;
  }

  /// @brief Check if a line lies on another side of a second one in the two images.
  /// @param a The candidate with the line that has the sides.
  /// @param b The candidate with the other line.
  /// @return True if both sides are certain and differ.
  static bool changesSide(const Node& a, const Node& b) {
    // the sign alone rules out most pairs
    if ((a.left.distance(b.left.start) > 0) == (a.right.distance(b.right.start) > 0)) return false;
    return side(a.left, b.left) * side(a.right, b.right) < 0;
  }

  /// @brief Check if two candidates cannot both be matches.
  /// @param a The first candidate.
  /// @param b The second candidate.
  /// @return True if they share a line, or if one lies on another side of the other in the two images.
  static bool conflict(const Node& a, const Node& b) {
    return a.match.queryIdx == b.match.queryIdx || a.match.matchIdx == b.match.matchIdx || changesSide(a, b) ||
           changesSide(b, a);
  }

  /// @brief Choose the matches among the candidates.
  /// @param nodes The candidates.
  /// @return The matches, the most consistent one first.
  static std::vector<DescriptorMatch<FT>> select(const std::vector<Node>& nodes) {
    std::vector<DescriptorMatch<FT>> matches;
    if (nodes.empty()) return matches;
    const std::vector<double> scores = principalEigenvector(buildGraph(nodes));
    const double least = static_cast<double>(minScore) * std::accumulate(scores.begin(), scores.end(), 0.0) /
                         static_cast<double>(scores.size());

    std::vector<std::size_t> order(nodes.size());
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::stable_sort(order.begin(), order.end(),
                     [&scores](std::size_t a, std::size_t b) { return scores[a] > scores[b]; });

    std::vector<std::size_t> taken;
    for (const std::size_t i : order) {
      if (!(scores[i] > 0) || scores[i] < least) break;
      const Node& node = nodes[i];
      if (std::any_of(taken.begin(), taken.end(), [&](std::size_t t) { return conflict(nodes[t], node); })) continue;
      taken.push_back(i);
      matches.push_back(node.match);
    }
    return matches;
  }
};

}  // namespace lsfm
