//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_tracer.hpp
/// @brief Line-oriented edge segment tracing and extraction.
/// Provides methods to trace edges with a preference for line-like structures,
/// breaking curves and emphasizing straight-line segments.

#pragma once

#include <edge/edge_segment.hpp>
#include <geometry/line.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>

namespace lsfm {

/// @brief Line-oriented edge tracer for extracting straight edge segments.
/// Traces edges with a preference for line-like structures, breaking at curves
/// and emphasizing straight-line segments from binary or magnitude edge maps.
/// @tparam FT Floating-point type
/// @tparam LPT Line point template (default: Vec2)
/// @tparam PT Point type (default: Vec2i)
/// @tparam DM Direction map quantization (4 or 8, default: 8)
template <class FT, template <class> class LPT = Vec2, class PT = Vec2i, int DM = 8>
class LineTracer : public ValueManager {
 public:
  /// @typedef float_type
  /// @brief Floating-point type
  typedef FT float_type;

  /// @typedef point_type
  /// @brief Point type
  typedef PT point_type;

  /// @typedef PointVector
  /// @brief Vector of points
  typedef std::vector<PT> PointVector;

 private:
  int minPix_, maxGap_, searchSteps_;
  IndexVector indexes_;
  PointVector points_;
  EdgeSegmentVector segments_;

  cv::Mat edgeMap_;

  void init() {
    this->add("edge_min_pix", std::bind(&LineTracer<FT, LPT, PT, DM>::valueMinPix, this, std::placeholders::_1),
              "Minimum line support pixels. Line LineTracer with less pixels than that are rejected.");
    this->add("edge_max_gap", std::bind(&LineTracer<FT, LPT, PT, DM>::valueMaxGap, this, std::placeholders::_1),
              "Maximum allowed gap between points on the same line to link them.");
    this->add("edge_Search_steps",
              std::bind(&LineTracer<FT, LPT, PT, DM>::valueSearchSteps, this, std::placeholders::_1),
              "Number of left and right searching steps of a given coodinate (Range: 0-10).");
  }

  void clear() {
    segments_.clear();
    indexes_.clear();
    points_.clear();
  }

 public:
  LineTracer(int minPix = 10, int maxGap = 3, int searchSteps = 2)
      : minPix_(minPix), maxGap_(maxGap), searchSteps_(searchSteps), indexes_(), points_(), segments_(), edgeMap_() {
    init();
  }

  LineTracer(const ValueManager::NameValueVector& options)
      : minPix_(10), maxGap_(3), searchSteps_(2), indexes_(), points_(), segments_(), edgeMap_() {
    init();
    this->value(options);
  }

  LineTracer(ValueManager::InitializerList options)
      : minPix_(10), maxGap_(3), searchSteps_(2), indexes_(), points_(), segments_(), edgeMap_() {
    init();
    this->value(options);
  }

  Value valueMaxGap(const Value& v = Value::NAV()) {
    if (v.type()) maxGap_ = v.getInt();
    return maxGap_;
  }

  Value valueMinPix(const Value& v = Value::NAV()) {
    if (v.type()) minPix_ = v.getInt();
    return minPix_;
  }

  Value valueSearchSteps(const Value& v = Value::NAV()) {
    if (v.type() && v.getInt() >= 0 && v.getInt() < 11) searchSteps_ = v.getInt();
    return searchSteps_;
  }

  inline const EdgeSegmentVector& segments() const { return segments_; }

  inline const IndexVector& indexes() const { return indexes_; }

  inline const PointVector& points() const { return points_; }

  inline cv::Mat edgeMap() const { return edgeMap_; }

  inline void traceBinary(const Line2Vector<FT, LPT>& lines, const cv::Mat& edgeMap) {
    clear();
    edgeMap_ = edgeMap.clone();
    segments_.reserve(lines.size() * 10);
    points_.reserve(lines.size() * 1000);
    indexes_.reserve(lines.size() * 1000);
    int id = 0;
    for_each(lines.begin(), lines.end(), [&, this](const Line<FT, LPT>& line) {
      traceBinary(line, edgeMap_, this->points_, this->indexes_, this->segments_, id++);
    });
  }

  inline void traceDirmap(const Line2Vector<FT, LPT>& lines, const cv::Mat& edgeMap) {
    clear();
    edgeMap_ = edgeMap.clone();
    segments_.reserve(lines.size() * 10);
    points_.reserve(lines.size() * 1000);
    indexes_.reserve(lines.size() * 1000);
    int id = 0;
    for_each(lines.begin(), lines.end(), [&, this](const Line<FT, LPT>& line) {
      traceDirmap(line, edgeMap_, this->points_, this->indexes_, this->segments_, id++);
    });
  }

  inline void traceDirmap(const Line2Vector<FT, LPT>& lines, const cv::Mat& edgeMap, const cv::Mat& dirMap) {
    clear();
    edgeMap_ = edgeMap.clone();
    segments_.reserve(lines.size() * 10);
    points_.reserve(lines.size() * 1000);
    indexes_.reserve(lines.size() * 1000);
    int id = 0;
    for_each(lines.begin(), lines.end(), [&, this](const Line<FT, LPT>& line) {
      traceDirmap(line, edgeMap_, dirMap, this->points_, this->indexes_, this->segments_, id++);
    });
  }

  inline void traceBinary(const LineSegment2Vector<FT, LPT>& lines, const cv::Mat& edgeMap) {
    clear();
    edgeMap_ = edgeMap.clone();
    segments_.reserve(lines.size() * 10);
    points_.reserve(lines.size() * 1000);
    indexes_.reserve(lines.size() * 1000);
    int id = 0;
    for_each(lines.begin(), lines.end(), [&, this](const LineSegment<FT, LPT>& line) {
      traceBinary(line, edgeMap_, this->points_, this->indexes_, this->segments_, id++);
    });
  }

  inline void traceDirmap(const LineSegment2Vector<FT, LPT>& lines, const cv::Mat& edgeMap) {
    clear();
    edgeMap_ = edgeMap.clone();
    segments_.reserve(lines.size() * 10);
    points_.reserve(lines.size() * 1000);
    indexes_.reserve(lines.size() * 1000);
    int id = 0;
    for_each(lines.begin(), lines.end(), [&, this](const LineSegment<FT, LPT>& line) {
      traceDirmap(line, edgeMap_, this->points_, this->indexes_, this->segments_, id++);
    });
  }

  inline void traceDirmap(const LineSegment2Vector<FT, LPT>& lines, const cv::Mat& edgeMap, const cv::Mat& dirMap) {
    clear();
    edgeMap_ = edgeMap.clone();
    segments_.reserve(lines.size() * 10);
    points_.reserve(lines.size() * 1000);
    indexes_.reserve(lines.size() * 1000);
    int id = 0;
    for_each(lines.begin(), lines.end(), [&, this](const LineSegment<FT, LPT>& line) {
      traceDirmap(line, edgeMap_, dirMap, this->points_, this->indexes_, this->segments_, id++);
    });
  }

  inline void traceBinary(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceBinaryTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          const cv::Mat& dirMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, dirMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  inline void traceBinary(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceBinaryTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSegments, id);
  }

  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSegments, id);
  }

  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          const cv::Mat& dirMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, dirMap, outSupportPoints, outSegments, id);
  }

  inline void traceBinary(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap))
      traceBinaryTrimmed(lineTrimmed, edgeMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  inline void traceDirmap(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap))
      traceDirmapTrimmed(lineTrimmed, edgeMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  inline void traceDirmap(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          const cv::Mat& dirMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap))
      traceDirmapTrimmed(lineTrimmed, edgeMap, dirMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  inline void traceBinary(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap)) traceBinaryTrimmed(lineTrimmed, edgeMap, outSupportPoints, outSegments, id);
  }

  inline void traceDirmap(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap)) traceDirmapTrimmed(lineTrimmed, edgeMap, outSupportPoints, outSegments, id);
  }

  inline void traceDirmap(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          const cv::Mat& dirMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap))
      traceDirmapTrimmed(lineTrimmed, edgeMap, dirMap, outSupportPoints, outSegments, id);
  }

  inline void traceBinaryTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 PointVector& outSupportPoints,
                                 IndexVector& outSupportIndexes,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    traceSteps(line, outSupportIndexes.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeBinary(pos, xMain, edgeMap, outSupportPoints, &outSupportIndexes);
    });
  }

  inline void traceDirmapTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 PointVector& outSupportPoints,
                                 IndexVector& outSupportIndexes,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    const char dir = lineDirection(line);
    traceSteps(line, outSupportIndexes.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeDirmap(pos, xMain, edgeMap, dir, outSupportPoints, &outSupportIndexes);
    });
  }

  inline void traceDirmapTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 const cv::Mat& dirMap,
                                 PointVector& outSupportPoints,
                                 IndexVector& outSupportIndexes,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    const char dir = lineDirection(line);
    traceSteps(line, outSupportIndexes.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeEdgeAndDirmap(pos, xMain, edgeMap, dirMap, dir, outSupportPoints, &outSupportIndexes);
    });
  }

  inline void traceBinaryTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 PointVector& outSupportPoints,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    traceSteps(line, outSupportPoints.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeBinary(pos, xMain, edgeMap, outSupportPoints, nullptr);
    });
  }

  inline void traceDirmapTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 PointVector& outSupportPoints,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    const char dir = lineDirection(line);
    traceSteps(line, outSupportPoints.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeDirmap(pos, xMain, edgeMap, dir, outSupportPoints, nullptr);
    });
  }

  inline void traceDirmapTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 const cv::Mat& dirMap,
                                 PointVector& outSupportPoints,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    const char dir = lineDirection(line);
    traceSteps(line, outSupportPoints.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeEdgeAndDirmap(pos, xMain, edgeMap, dirMap, dir, outSupportPoints, nullptr);
    });
  }

  inline void tracePoints(const index_type* beg,
                          const index_type* end,
                          EdgeSegmentVector& outSegments,
                          size_t cols,
                          size_t offset = 0,
                          int id = 0) {
    static_cast<void>(id);
    const index_type* last = beg;
    const PT lastPoint, currentPoint;
    index2Point(*beg, lastPoint, cols);
    ptrdiff_t dist = 0;
    ++beg;
    for (; beg < end; ++beg) {
      index2Point(*beg, currentPoint, cols);
      if (std::abs(getX(lastPoint) - getX(currentPoint)) > maxGap_ ||
          std::abs(getY(lastPoint) - getY(currentPoint)) > maxGap_) {
        dist = beg - last;
        if (dist > minPix_) outSegments.push_back(EdgeSegment(offset, offset + static_cast<size_t>(dist)));
        offset += static_cast<size_t>(dist);
        last = beg;
        lastPoint = currentPoint;
      }
    }
    dist = beg - last;
    if (dist > minPix_) outSegments.push_back(EdgeSegment(offset, offset + static_cast<size_t>(dist)));
  }

  inline void tracePoints(const EdgeSegment& seg,
                          const IndexVector& supportPoints,
                          EdgeSegmentVector& outSegments,
                          size_t cols,
                          int id = 0) {
    static_cast<void>(cols);
    if (supportPoints.empty() || supportPoints.size() < seg.end()) return;
    tracePoints(supportPoints.data() + seg.begin(), supportPoints.data() + seg.end(), outSegments, 0, id);
  }

  inline void tracePoints(const IndexVector& supportPoints, EdgeSegmentVector& outSegments, size_t cols, int id = 0) {
    if (supportPoints.empty()) return;

    tracePoints(supportPoints.data(), supportPoints.data() + supportPoints.size(), outSegments, 0, cols, id);
  }

  inline void tracePoints(const index_type* beg,
                          const index_type* end,
                          EdgeSegmentVector& outSegments,
                          PointVector& outPoints,
                          size_t cols,
                          size_t offset = 0,
                          int id = 0) {
    static_cast<void>(id);
    const index_type* last = beg;
    const PT lastPoint, currentPoint;
    index2Point(*beg, lastPoint, cols);
    outPoints.clear();
    outPoints.reserve(static_cast<size_t>(end - beg));
    outPoints.push_back(lastPoint);
    ptrdiff_t dist = 0;
    ++beg;
    for (; beg < end; ++beg) {
      index2Point(*beg, currentPoint, cols);
      outPoints.push_back(currentPoint);
      if (std::abs(getX(lastPoint) - getX(currentPoint)) > maxGap_ ||
          std::abs(getY(lastPoint) - getY(currentPoint)) > maxGap_) {
        dist = beg - last;
        if (dist > minPix_) outSegments.push_back(EdgeSegment(offset, offset + static_cast<size_t>(dist)));
        offset += static_cast<size_t>(dist);
        last = beg;
        lastPoint = currentPoint;
      }
    }
    dist = beg - last;
    if (dist > minPix_) outSegments.push_back(EdgeSegment(offset, offset + static_cast<size_t>(dist)));
  }

  inline void tracePoints(const EdgeSegment& seg,
                          const IndexVector& supportPoints,
                          EdgeSegmentVector& outSegments,
                          PointVector& outPoints,
                          size_t cols,
                          int id = 0) {
    if (supportPoints.empty() || supportPoints.size() < seg.end()) return;
    tracePoints(supportPoints.data() + seg.begin(), supportPoints.data() + seg.end(), outSegments, outPoints, 0, cols,
                id);
  }

  inline void tracePoints(const IndexVector& supportPoints,
                          EdgeSegmentVector& outSegments,
                          PointVector& outPoints,
                          size_t cols,
                          int id = 0) {
    if (supportPoints.empty()) return;

    tracePoints(supportPoints.data(), supportPoints.data() + supportPoints.size(), outSegments, outPoints, 0, cols, id);
  }

  inline void tracePoints(const PT* beg, const PT* end, EdgeSegmentVector& outSegments, size_t offset = 0, int id = 0) {
    static_cast<void>(id);
    const PT* last = beg;
    ptrdiff_t dist = 0;
    ++beg;
    for (; beg < end; ++beg) {
      if (std::abs(getX(*last) - getX(*beg)) > maxGap_ || std::abs(getY(*last) - getY(*beg)) > maxGap_) {
        dist = beg - last;
        if (dist > minPix_) outSegments.push_back(EdgeSegment(offset, offset + static_cast<size_t>(dist)));
        offset += static_cast<size_t>(dist);
        last = beg;
      }
    }
    dist = beg - last;
    if (dist > minPix_) outSegments.push_back(EdgeSegment(offset, offset + static_cast<size_t>(dist)));
  }

  inline void tracePoints(const EdgeSegment& seg,
                          const std::vector<PT>& supportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    if (supportPoints.empty() || supportPoints.size() < seg.end()) return;

    tracePoints(supportPoints.data() + seg.begin(), supportPoints.data() + seg.end(), outSegments, 0, id);
  }

  inline void tracePointList(const std::vector<PT>& supportPoints, EdgeSegmentVector& outSegments, int id = 0) {
    if (supportPoints.empty()) return;
    tracePoints(supportPoints.data(), supportPoints.data() + supportPoints.size(), outSegments, 0, id);
  }

 private:
  /// @brief Rounding error, in pixels, that the ends of a segment may have and still reach a pixel.
  static constexpr FT kEndTolerance = static_cast<FT>(0.001);

  /// @brief How far from a line, in pixels, the search finds an edge pixel.
  ///
  /// @return The search steps and the half pixel by which a position is rounded.
  FT searchReach() const { return static_cast<FT>(searchSteps_) + static_cast<FT>(0.5); }

  /// @brief The part of an infinite line whose search can reach the image, running the way the line does.
  ///
  /// @param line The infinite line.
  /// @param map A map of the image's size.
  /// @return The segment, empty if the line passes the image too far away.
  LineSegment<FT, LPT> trimLine(const Line<FT, LPT>& line, const cv::Mat& map) const {
    const FT margin = searchReach();
    LineSegment<FT, LPT> ret = trim2Box<FT>(line, static_cast<FT>(map.cols - 1) + margin,
                                            static_cast<FT>(map.rows - 1) + margin, -margin, -margin);
    // trim2Box lets its segment run toward the larger coordinate, whichever way the line runs
    if (ret.directionX() * line.directionX() + ret.directionY() * line.directionY() < FT(0)) ret.normalFlip();
    return ret;
  }

  /// @brief Trims a segment to the part whose search can reach the image.
  ///
  /// @param line The segment, trimmed in place.
  /// @param map A map of the image's size.
  /// @return False if nothing of the segment is left.
  bool trimSegment(LineSegment<FT, LPT>& line, const cv::Mat& map) const {
    const FT margin = searchReach();
    const FT low = std::min(line.start(), line.end()) - kEndTolerance;
    const FT high = std::max(line.start(), line.end()) + kEndTolerance;
    if (!line.trim2Box(static_cast<FT>(map.cols - 1) + margin, static_cast<FT>(map.rows - 1) + margin, -margin,
                       -margin))
      return false;
    // trim2Box moves a segment outside the box to the point where its infinite line enters the box
    return std::max(line.start(), line.end()) >= low && std::min(line.start(), line.end()) <= high;
  }

  /// @brief Finds the positions a segment passes, one for each pixel along its main axis, both ends included.
  ///
  /// @param line The segment to follow.
  /// @param delta Receives the step from one position to the next, one pixel along the main axis.
  /// @param startPoint Receives the first position; position i is startPoint + delta * i.
  /// @param steps Receives the number of positions, 0 if no pixel lies between the ends.
  /// @return True if x is the main axis, false if y is.
  bool prepare(const LineSegment<FT, LPT>& line, LPT<FT>& delta, LPT<FT>& startPoint, size_t& steps) const {
    delta = line.direction();
    LPT<FT> endPoint;
    line.endPoints(startPoint, endPoint);
    const bool xMain = std::abs(getX(delta)) >= std::abs(getY(delta));
    const FT mainDelta = xMain ? getX(delta) : getY(delta);
    FT scale = 1;
    scale /= std::abs(mainDelta);
    delta *= scale;

    // Round the ends inward, seen in the direction of the line. An end that misses a pixel position by the rounding
    // error of the line's coordinates still reaches it.
    const bool forward = mainDelta > FT(0);
    const FT inward = forward ? kEndTolerance : -kEndTolerance;
    const FT from = (xMain ? getX(startPoint) : getY(startPoint)) - inward;
    const FT to = (xMain ? getX(endPoint) : getY(endPoint)) + inward;
    const FT first = forward ? std::ceil(from) : std::floor(from);
    const FT last = forward ? std::floor(to) : std::ceil(to);
    const FT distance = forward ? last - first : first - last;
    steps = distance < FT(0) ? 0 : static_cast<size_t>(distance) + 1;

    if (xMain) {
      setX(startPoint, first);
      setY(startPoint, line.y(first));
    } else {
      setX(startPoint, line.x(first));
      setY(startPoint, first);
    }
    return xMain;
  }

  /// @brief Looks for an edge pixel across a line, nearest first and inside the map.
  ///
  /// Visits the offsets 0, 1, -1, 2, -2, ... up to searchSteps_ from the position, in y for an x-major line and in x
  /// for a y-major one.
  ///
  /// @tparam EdgeTest Callable that says whether a pixel is on an edge.
  /// @param pos Position on the line.
  /// @param xMain Whether x is the line's main axis.
  /// @param map The map whose size bounds the search.
  /// @param pixel Receives the pixel found.
  /// @param isEdge The test of a pixel.
  /// @return True if a pixel was found.
  template <class EdgeTest>
  bool searchAcross(const LPT<FT>& pos, bool xMain, const cv::Mat& map, PT& pixel, EdgeTest isEdge) const {
    const int x = static_cast<int>(std::round(getX(pos)));
    const int y = static_cast<int>(std::round(getY(pos)));
    for (int i = 0; i <= searchSteps_ * 2; ++i) {
      const int offset = i % 2 != 0 ? (i + 1) / 2 : -(i / 2);
      const int col = xMain ? x : x + offset;
      const int row = xMain ? y + offset : y;
      if (col < 0 || col >= map.cols || row < 0 || row >= map.rows) continue;
      pixel = PT(col, row);
      if (isEdge(pixel)) return true;
    }
    return false;
  }

  /// @brief Appends a pixel to the support points and, where they are collected, its index to the indexes.
  ///
  /// @param pixel The pixel.
  /// @param cols Width of the image.
  /// @param outSupportPoints Receives the pixel.
  /// @param outSupportIndexes Receives its index; may be null.
  static void keep(const PT& pixel, int cols, PointVector& outSupportPoints, IndexVector* outSupportIndexes) {
    outSupportPoints.push_back(pixel);
    if (outSupportIndexes != nullptr) outSupportIndexes->push_back(point2Index(pixel, cols));
  }

  /// @brief The direction of a line's normal, quantized as a direction map is.
  ///
  /// @param line The line.
  /// @return The direction, 0 to DM - 1.
  static char lineDirection(const Line<FT, LPT>& line) {
    return mapDir<DM>(static_cast<float>(line.normalX()), static_cast<float>(line.normalY()));
  }

  /// @brief Whether a pixel of the direction map lies on an edge that runs like the line, of either contrast.
  ///
  /// Both directions are compared modulo 180 degrees and may differ by 45 degrees. A pixel the map does not mark, with
  /// a negative direction, never does.
  ///
  /// @param lineDir Direction of the line's normal.
  /// @param pixelDir Direction of the pixel in the map.
  /// @return True if the orientations fit.
  static bool sameOrientation(char lineDir, schar pixelDir) {
    return pixelDir >= 0 && absDiff<4>(static_cast<char>(lineDir % 4 - pixelDir % 4)) <= 1;
  }

  /// @brief Takes the edge pixel of a binary edge map and clears it there.
  ///
  /// @param pos Position on the line.
  /// @param xMain Whether x is the line's main axis.
  /// @param edgeMap Binary edge map.
  /// @param outSupportPoints Receives the pixel.
  /// @param outSupportIndexes Receives its index; may be null.
  /// @return True if a pixel was taken.
  bool takeBinary(const LPT<FT>& pos,
                  bool xMain,
                  cv::Mat& edgeMap,
                  PointVector& outSupportPoints,
                  IndexVector* outSupportIndexes) const {
    PT pixel;
    if (!searchAcross(pos, xMain, edgeMap, pixel,
                      [&](const PT& p) { return edgeMap.at<uchar>(getY(p), getX(p)) != 0; }))
      return false;
    edgeMap.at<uchar>(getY(pixel), getX(pixel)) = 0;
    keep(pixel, edgeMap.cols, outSupportPoints, outSupportIndexes);
    return true;
  }

  /// @brief Takes the edge pixel of a direction map, which is -1 where there is no edge, and clears it there.
  ///
  /// @param pos Position on the line.
  /// @param xMain Whether x is the line's main axis.
  /// @param dirMap Direction map.
  /// @param dir Direction of the line's normal.
  /// @param outSupportPoints Receives the pixel.
  /// @param outSupportIndexes Receives its index; may be null.
  /// @return True if a pixel was taken, false also if the nearest edge pixel is badly orientated.
  bool takeDirmap(const LPT<FT>& pos,
                  bool xMain,
                  cv::Mat& dirMap,
                  char dir,
                  PointVector& outSupportPoints,
                  IndexVector* outSupportIndexes) const {
    PT pixel;
    if (!searchAcross(pos, xMain, dirMap, pixel, [&](const PT& p) { return dirMap.at<schar>(getY(p), getX(p)) > -1; }))
      return false;
    schar& val = dirMap.at<schar>(getY(pixel), getX(pixel));
    // stop directly if we find badly orientated data
    if (!sameOrientation(dir, val)) return false;
    val = -1;
    keep(pixel, dirMap.cols, outSupportPoints, outSupportIndexes);
    return true;
  }

  /// @brief Takes the edge pixel of a binary edge map whose direction fits, and clears it there.
  ///
  /// @param pos Position on the line.
  /// @param xMain Whether x is the line's main axis.
  /// @param edgeMap Binary edge map.
  /// @param dirMap Direction map of the same size.
  /// @param dir Direction of the line's normal.
  /// @param outSupportPoints Receives the pixel.
  /// @param outSupportIndexes Receives its index; may be null.
  /// @return True if a pixel was taken, false also if the nearest edge pixel is badly orientated.
  bool takeEdgeAndDirmap(const LPT<FT>& pos,
                         bool xMain,
                         cv::Mat& edgeMap,
                         const cv::Mat& dirMap,
                         char dir,
                         PointVector& outSupportPoints,
                         IndexVector* outSupportIndexes) const {
    PT pixel;
    if (!searchAcross(pos, xMain, edgeMap, pixel,
                      [&](const PT& p) { return edgeMap.at<uchar>(getY(p), getX(p)) != 0; }))
      return false;
    // stop directly if we find badly orientated data
    if (!sameOrientation(dir, dirMap.at<schar>(getY(pixel), getX(pixel)))) return false;
    edgeMap.at<uchar>(getY(pixel), getX(pixel)) = 0;
    keep(pixel, edgeMap.cols, outSupportPoints, outSupportIndexes);
    return true;
  }

  /// @brief Follows a segment and groups the pixels taken along it into edge segments.
  ///
  /// @tparam TakePixel Callable that takes the pixel at a position and says whether there was one.
  /// @param line The segment to follow.
  /// @param beg Position of the first taken pixel in the support vector.
  /// @param outSegments Receives the edge segments.
  /// @param id Number of the line, given to its edge segments.
  /// @param takePixel Called with each position of the segment and whether x is its main axis.
  template <class TakePixel>
  void traceSteps(
      const LineSegment<FT, LPT>& line, size_t beg, EdgeSegmentVector& outSegments, int id, TakePixel takePixel) const {
    if (line.empty()) return;

    LPT<FT> delta, startPoint;
    size_t gapCount = 0, pixCount = 0, steps = 0;
    const bool xMain = prepare(line, delta, startPoint, steps);
    const auto close = [&]() {
      if (pixCount >= static_cast<size_t>(minPix_))
        outSegments.push_back(EdgeSegment(beg, beg + pixCount, ES_NONE, id));
    };

    for (size_t i = 0; i != steps; ++i) {
      const FT step = static_cast<FT>(i);
      const LPT<FT> pos(getX(startPoint) + getX(delta) * step, getY(startPoint) + getY(delta) * step);
      if (takePixel(pos, xMain)) {
        gapCount = 0;
        ++pixCount;
      } else
        ++gapCount;
      if (gapCount > static_cast<size_t>(maxGap_)) {
        close();
        beg += pixCount;
        pixCount = 0;
        gapCount = 0;
      }
    }
    close();
  }
};
}  // namespace lsfm
