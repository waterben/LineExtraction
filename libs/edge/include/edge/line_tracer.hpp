//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_tracer.hpp
/// @brief Line-oriented edge segment tracing and extraction.
/// Collects the edge pixels that support given lines or line segments and groups them into edge segments.

#pragma once

#include <edge/edge_segment.hpp>
#include <geometry/line.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>

namespace lsfm {

/// @brief Line-oriented edge tracer: collects the edge pixels along given lines.
/// Follows each line or line segment one pixel at a time through a binary edge map or a direction map,
/// searches a few pixels to either side, and starts a new edge segment after too long a gap.
/// @tparam FT Floating-point type
/// @tparam LPT Line point template (default: Vec2)
/// @tparam PT Point type (default: Vec2i)
/// @tparam DM Direction map quantization (4 or 8, default: 8)
template <class FT, template <class> class LPT = Vec2, class PT = Vec2i, int DM = 8>
class LineTracer : public ValueManager {
 public:
  /// @brief Floating-point type
  typedef FT float_type;

  /// @brief Point type
  typedef PT point_type;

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
  /// @brief Construct a line tracer.
  ///
  /// @param minPix Fewest pixels a segment must have to be kept
  /// @param maxGap Most successive positions without a pixel that a segment may bridge
  /// @param searchSteps How many pixels to either side of a line are searched; not checked against its range here
  LineTracer(int minPix = 10, int maxGap = 3, int searchSteps = 2)
      : minPix_(minPix), maxGap_(maxGap), searchSteps_(searchSteps), indexes_(), points_(), segments_(), edgeMap_() {
    init();
  }

  /// @brief Construct with default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  LineTracer(const ValueManager::NameValueVector& options)
      : minPix_(10), maxGap_(3), searchSteps_(2), indexes_(), points_(), segments_(), edgeMap_() {
    init();
    this->value(options);
  }

  /// @brief Construct with default settings, then apply named parameter values.
  ///
  /// @param options Parameter names and values to set
  LineTracer(ValueManager::InitializerList options)
      : minPix_(10), maxGap_(3), searchSteps_(2), indexes_(), points_(), segments_(), edgeMap_() {
    init();
    this->value(options);
  }

  /// @brief Get or set the maximum gap (edge_max_gap).
  ///
  /// @param v Value object with the new value; Value::NAV() only reads
  /// @return The maximum gap, after the change if one was made
  Value valueMaxGap(const Value& v = Value::NAV()) {
    if (v.type()) maxGap_ = v.getInt();
    return maxGap_;
  }

  /// @brief Get or set the fewest pixels of a segment (edge_min_pix).
  ///
  /// @param v Value object with the new value; Value::NAV() only reads
  /// @return The minimum, after the change if one was made
  Value valueMinPix(const Value& v = Value::NAV()) {
    if (v.type()) minPix_ = v.getInt();
    return minPix_;
  }

  /// @brief Get or set the number of search steps to either side of a line.
  ///
  /// Values outside of 0 to 10 are ignored.
  ///
  /// @param v Value object with the new value; Value::NAV() only reads
  /// @return The number of search steps, after the change if one was made
  Value valueSearchSteps(const Value& v = Value::NAV()) {
    if (v.type() && v.getInt() >= 0 && v.getInt() < 11) searchSteps_ = v.getInt();
    return searchSteps_;
  }

  /// @brief Get the edge segments of the last trace of a whole list of lines.
  ///
  /// @return Segments as ranges of points() and indexes(), with the position of their line in the list as id
  inline const EdgeSegmentVector& segments() const { return segments_; }

  /// @brief Get the linear indices of the supporting pixels of the last trace of a whole list of lines.
  ///
  /// @return Indices in the order the pixels were taken
  inline const IndexVector& indexes() const { return indexes_; }

  /// @brief Get the supporting pixels of the last trace of a whole list of lines.
  ///
  /// @return Points in the order they were taken
  inline const PointVector& points() const { return points_; }

  /// @brief Get the working copy of the map of the last trace of a whole list of lines.
  ///
  /// @return The map with the taken pixels cleared; the data is shared, not copied
  inline cv::Mat edgeMap() const { return edgeMap_; }

  /// @brief Collect the supporting pixels of a list of lines from a binary edge map.
  ///
  /// Every edge pixel found along a line is taken for that line only.
  /// The results replace those of the previous call.
  ///
  /// @param lines Infinite lines, traced in this order
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge; not modified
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

  /// @brief Collect the supporting pixels of a list of lines from a direction map.
  ///
  /// A pixel counts only if its direction fits the line. Where the nearest edge pixel does not fit, the
  /// position counts as empty.
  /// The results replace those of the previous call.
  ///
  /// @param lines Infinite lines, traced in this order
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge; not modified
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

  /// @brief Collect the supporting pixels of a list of lines from a binary edge map and a direction map.
  ///
  /// Edge pixels come from edgeMap, and one counts only if its direction in dirMap fits the line.
  /// The results replace those of the previous call.
  ///
  /// @param lines Infinite lines, traced in this order
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge; not modified
  /// @param dirMap Direction map (CV_8S) of the same size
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

  /// @brief Collect the supporting pixels of a list of segments from a binary edge map.
  ///
  /// Every edge pixel found along a line is taken for that line only.
  /// The results replace those of the previous call.
  ///
  /// @param lines Line segments, traced in this order
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge; not modified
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

  /// @brief Collect the supporting pixels of a list of segments from a direction map.
  ///
  /// A pixel counts only if its direction fits the line. Where the nearest edge pixel does not fit, the
  /// position counts as empty.
  /// The results replace those of the previous call.
  ///
  /// @param lines Line segments, traced in this order
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge; not modified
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

  /// @brief Collect the supporting pixels of a list of segments from a binary edge map and a direction map.
  ///
  /// Edge pixels come from edgeMap, and one counts only if its direction in dirMap fits the line.
  /// The results replace those of the previous call.
  ///
  /// @param lines Line segments, traced in this order
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge; not modified
  /// @param dirMap Direction map (CV_8S) of the same size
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

  /// @brief Collect the supporting pixels of an infinite line from a binary edge map.
  ///
  /// The results are appended to the output vectors.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Line, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
  inline void traceBinary(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceBinaryTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  /// @brief Collect the supporting pixels of an infinite line from a direction map.
  ///
  /// The results are appended to the output vectors. A pixel counts only if its direction fits the line.
  ///
  /// The pixels taken are set to -1 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Line, traced where it passes the image
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  /// @brief Collect the supporting pixels of an infinite line from a binary edge map and a direction map.
  ///
  /// The results are appended to the output vectors. An edge pixel counts only if its direction in dirMap fits
  /// the line.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Line, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param dirMap Direction map (CV_8S) of the same size; only read
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          const cv::Mat& dirMap,
                          PointVector& outSupportPoints,
                          IndexVector& outSupportIndexes,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, dirMap, outSupportPoints, outSupportIndexes, outSegments, id);
  }

  /// @brief Collect the supporting pixels of an infinite line from a binary edge map.
  ///
  /// The results are appended to the output vectors.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Line, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
  inline void traceBinary(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceBinaryTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSegments, id);
  }

  /// @brief Collect the supporting pixels of an infinite line from a direction map.
  ///
  /// The results are appended to the output vectors. A pixel counts only if its direction fits the line.
  ///
  /// The pixels taken are set to -1 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Line, traced where it passes the image
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, outSupportPoints, outSegments, id);
  }

  /// @brief Collect the supporting pixels of an infinite line from a binary edge map and a direction map.
  ///
  /// The results are appended to the output vectors. An edge pixel counts only if its direction in dirMap fits
  /// the line.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Line, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param dirMap Direction map (CV_8S) of the same size; only read
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
  inline void traceDirmap(const Line<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          const cv::Mat& dirMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    traceDirmapTrimmed(trimLine(line, edgeMap), edgeMap, dirMap, outSupportPoints, outSegments, id);
  }

  /// @brief Collect the supporting pixels of a line segment from a binary edge map.
  ///
  /// The results are appended to the output vectors.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of a line segment from a direction map.
  ///
  /// The results are appended to the output vectors. A pixel counts only if its direction fits the line.
  ///
  /// The pixels taken are set to -1 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment, traced where it passes the image
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of a line segment from a binary edge map and a direction map.
  ///
  /// The results are appended to the output vectors. An edge pixel counts only if its direction in dirMap fits
  /// the line.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param dirMap Direction map (CV_8S) of the same size; only read
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of a line segment from a binary edge map.
  ///
  /// The results are appended to the output vectors.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
  inline void traceBinary(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap)) traceBinaryTrimmed(lineTrimmed, edgeMap, outSupportPoints, outSegments, id);
  }

  /// @brief Collect the supporting pixels of a line segment from a direction map.
  ///
  /// The results are appended to the output vectors. A pixel counts only if its direction fits the line.
  ///
  /// The pixels taken are set to -1 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment, traced where it passes the image
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
  inline void traceDirmap(const LineSegment<FT, LPT>& line,
                          const cv::Mat& edgeMap,
                          PointVector& outSupportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    LineSegment<FT, LPT> lineTrimmed = line;
    if (trimSegment(lineTrimmed, edgeMap)) traceDirmapTrimmed(lineTrimmed, edgeMap, outSupportPoints, outSegments, id);
  }

  /// @brief Collect the supporting pixels of a line segment from a binary edge map and a direction map.
  ///
  /// The results are appended to the output vectors. An edge pixel counts only if its direction in dirMap fits
  /// the line.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment, traced where it passes the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param dirMap Direction map (CV_8S) of the same size; only read
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of an already trimmed line segment from a binary edge map.
  ///
  /// The results are appended to the output vectors.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment that lies within the search reach of the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of an already trimmed line segment from a direction map.
  ///
  /// The results are appended to the output vectors. A pixel counts only if its direction fits the line.
  ///
  /// The pixels taken are set to -1 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment that lies within the search reach of the image
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of a trimmed line segment from a binary edge map and a direction map.
  ///
  /// The results are appended to the output vectors. An edge pixel counts only if its direction in dirMap fits
  /// the line.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment that lies within the search reach of the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param dirMap Direction map (CV_8S) of the same size; only read
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSupportIndexes Receives their linear indices
  /// @param[out] outSegments Receives the segments as ranges of outSupportIndexes
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of an already trimmed line segment from a binary edge map.
  ///
  /// The results are appended to the output vectors.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment that lies within the search reach of the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
  inline void traceBinaryTrimmed(const LineSegment<FT, LPT>& line,
                                 cv::Mat edgeMap,
                                 PointVector& outSupportPoints,
                                 EdgeSegmentVector& outSegments,
                                 int id = 0) {
    traceSteps(line, outSupportPoints.size(), outSegments, id, [&](const LPT<FT>& pos, bool xMain) {
      return takeBinary(pos, xMain, edgeMap, outSupportPoints, nullptr);
    });
  }

  /// @brief Collect the supporting pixels of an already trimmed line segment from a direction map.
  ///
  /// The results are appended to the output vectors. A pixel counts only if its direction fits the line.
  ///
  /// The pixels taken are set to -1 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment that lies within the search reach of the image
  /// @param edgeMap Direction map (CV_8S), -1 where there is no edge
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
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

  /// @brief Collect the supporting pixels of a trimmed line segment from a binary edge map and a direction map.
  ///
  /// The results are appended to the output vectors. An edge pixel counts only if its direction in dirMap fits
  /// the line.
  ///
  /// The pixels taken are set to 0 in edgeMap. The data is shared with the caller, so the caller's map changes.
  ///
  /// @param line Segment that lies within the search reach of the image
  /// @param edgeMap Binary edge map (CV_8U), non-zero on an edge
  /// @param dirMap Direction map (CV_8S) of the same size; only read
  /// @param[out] outSupportPoints Receives the pixels taken
  /// @param[out] outSegments Receives the segments as ranges of outSupportPoints
  /// @param id Number given to the segments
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

  /// @brief Splits a row of points into edge segments where the points are apart.
  ///
  /// Points more than edge_max_gap apart in x or y do not belong together, and a segment of fewer than edge_min_pix
  /// points is left out.
  /// @param beg First point.
  /// @param end End of the points.
  /// @param[out] outSegments The segments are added to it.
  /// @param offset Position of the first point in the vector the segments refer to.
  /// @param id Number given to the segments.
  inline void tracePoints(const PT* beg, const PT* end, EdgeSegmentVector& outSegments, size_t offset = 0, int id = 0) {
    if (beg >= end) return;
    const PT* first = beg;
    const auto close = [&](const PT* last) {
      const auto count = static_cast<size_t>(last - first);
      if (count >= static_cast<size_t>(std::max(minPix_, 0)))
        outSegments.push_back(EdgeSegment(offset, offset + count, ES_NONE, id));
      offset += count;
      first = last;
    };
    for (const PT* current = beg + 1; current != end; ++current) {
      const PT& previous = *(current - 1);
      if (std::abs(getX(previous) - getX(*current)) > maxGap_ || std::abs(getY(previous) - getY(*current)) > maxGap_)
        close(current);
    }
    close(end);
  }

  /// @brief Splits a part of the points into edge segments where the points are apart.
  /// @param seg The part. Nothing is added if it reaches beyond the points.
  /// @param supportPoints The points, which the segments refer to.
  /// @param[out] outSegments The segments are added to it.
  /// @param id Number given to the segments.
  inline void tracePoints(const EdgeSegment& seg,
                          const std::vector<PT>& supportPoints,
                          EdgeSegmentVector& outSegments,
                          int id = 0) {
    if (supportPoints.size() < seg.end()) return;
    tracePoints(supportPoints.data() + seg.begin(), supportPoints.data() + seg.end(), outSegments, seg.begin(), id);
  }

  /// @brief Splits points into edge segments where they are apart.
  /// @param supportPoints The points, which the segments refer to.
  /// @param[out] outSegments The segments are added to it.
  /// @param id Number given to the segments.
  inline void tracePointList(const std::vector<PT>& supportPoints, EdgeSegmentVector& outSegments, int id = 0) {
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
    return line.trim2Box(static_cast<FT>(map.cols - 1) + margin, static_cast<FT>(map.rows - 1) + margin, -margin,
                         -margin);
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
