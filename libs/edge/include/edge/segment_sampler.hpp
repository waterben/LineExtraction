//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file segment_sampler.hpp
/// @brief Edge segment sampling and interpolation utilities.
/// Provides methods to sample points along edge segments and interpolate values
/// from magnitude maps for analysis and validation.

#pragma once

#include <edge/edge_segment.hpp>
#include <edge/index.hpp>
#include <geometry/point.hpp>
#include <opencv2/core.hpp>
#include <utility/value_manager.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Abstract base class for edge segment point sampling.
/// Samples representative points from edge segments for further processing
/// such as line fitting or feature extraction.
/// @tparam PT Point type for sampled output
template <class PT>
class SegmentSampler : public ValueManager {
 public:
  /// @brief Not copied: the functors of the options are bound to this object.
  SegmentSampler(const SegmentSampler&) = delete;

  /// @brief Not assigned: the functors of the options are bound to this object.
  /// @return Nothing, as the operator is deleted.
  SegmentSampler& operator=(const SegmentSampler&) = delete;

  /// @brief Sampled point type
  typedef PT point_type;

  /// @brief Vector of sampled points
  typedef std::vector<PT> PointVector;

  /// @brief Process a point vector with column count for index conversion.
  /// @tparam PV Point or index vector type
  /// @tparam COLS Column count type (int or cv::Mat)
  /// @param v Input point/index vector
  /// @param cols Number of columns or matrix for index conversion
  template <class PV, class COLS>
  inline void process(const PV& v, const COLS& cols) {
    points_.clear();
    points_.reserve(v.size());
    segments_.clear();
    processSingle(v, cols);
  }

  /// @brief Process a range of points/indices.
  /// @tparam ITER Iterator type
  /// @tparam COLS Column count type
  /// @param beg Begin iterator
  /// @param end End iterator
  /// @param cols Number of columns or matrix
  template <class ITER, class COLS>
  inline void process(const ITER& beg, const ITER& end, const COLS& cols) {
    points_.clear();
    segments_.clear();
    if (beg == end) return;
    points_.reserve(static_cast<size_t>(end - beg));
    processImpl(&(*beg), &(*(end - 1)) + 1, cols);
  }

  /// @brief Process multiple point vectors.
  /// @tparam PVV Vector of point vectors type
  /// @tparam COLS Column count type
  /// @param vv Vector of point/index vectors
  /// @param cols Number of columns or matrix
  template <class PVV, class COLS>
  inline void processV(const PVV& vv, const COLS& cols) {
    points_.clear();
    segments_.clear();
    segments_.reserve(vv.size());
    std::for_each(vv.begin(), vv.end(), [&](const typename PVV::value_type& v) { processSingle(v, cols); });
  }

  /// @brief Process edge segments with their shared point index vector.
  /// @tparam COLS Column count type (int or cv::Mat)
  /// @param s Vector of edge segments
  /// @param points Shared index vector for all segments
  /// @param cols Number of columns or matrix for index conversion
  template <class COLS>
  inline void process(const EdgeSegmentVector& s, const IndexVector& points, const COLS& cols) {
    points_.clear();
    points_.reserve(points.size());
    segments_.clear();
    segments_.reserve(s.size());
    std::for_each(s.begin(), s.end(), [&](const EdgeSegment& seg) {
      processImpl(points.data() + seg.begin(), points.data() + seg.end(), cols, seg.flags());
    });
  }

  /// @brief Get the sampled points.
  /// @return Const reference to sampled point vector
  const PointVector& points() const { return points_; }

  /// @brief Get the output edge segments referencing the sampled points.
  /// @return Const reference to edge segment vector
  const EdgeSegmentVector& segments() const { return segments_; }

  /// @brief Get the name of this sampler.
  /// @return Name string
  virtual std::string name() const = 0;

 protected:
  SegmentSampler() : points_(), segments_() {}

  template <class PV, class COLS>
  inline void processSingle(const PV& v, const COLS& cols) {
    processImpl(v.data(), v.data() + v.size(), cols);
  }

  inline void processImpl(const index_type* beg, const index_type* end, const cv::Mat& cols, int flags = ES_NONE) {
    processImpl(beg, end, cols.cols, flags);
  }

  virtual void processImpl(const index_type* beg, const index_type* end, int cols, int flags = ES_NONE) = 0;

  PointVector points_;
  EdgeSegmentVector segments_;
};


/// @brief Uniform segment sampler with fixed spacing.
/// Samples points at regular intervals along each edge segment: its first point, one about every
/// distance() points after it, and its last point unless the segment is closed.
/// @tparam PT Point type for sampled output
template <class PT>
class UniformSegmentSampler : public SegmentSampler<PT> {
  int dist_, min_points_;
  using SegmentSampler<PT>::points_;
  using SegmentSampler<PT>::segments_;

 public:
  /// @brief Construct uniform sampler with spacing and minimum point count.
  /// @param dist Sampling distance (pixels between samples)
  /// @param mp Minimum number of points for a valid segment
  UniformSegmentSampler(int dist = 10, int mp = 15) : dist_(std::max(dist, 1)), min_points_(mp) {
    this->add("distance", std::bind(&UniformSegmentSampler<PT>::valueDistance, this, std::placeholders::_1),
              "Sampling distance.");
    this->add("min_points", std::bind(&UniformSegmentSampler<PT>::valueMinPoints, this, std::placeholders::_1),
              "Minimum number of points.");
  }

  /// @brief Get or set the sampling distance through the ValueManager interface.
  /// @param d New distance, or NAV to only read it
  /// @return Current sampling distance
  Value valueDistance(const Value& d = Value::NAV()) {
    if (d.type()) distance(d.getInt());
    return dist_;
  }

  /// @brief Get the sampling distance.
  /// @return Points between two samples
  int distance() const { return dist_; }

  /// @brief Set the sampling distance.
  /// @param d Points between two samples; a value below 1 sets 1
  void distance(int d) { dist_ = std::max(d, 1); }

  /// @brief Get or set the minimum number of points through the ValueManager interface.
  /// @param mp New minimum, or NAV to only read it
  /// @return Current minimum number of points
  Value valueMinPoints(const Value& mp = Value::NAV()) {
    if (mp.type()) minPoints(mp.getInt());
    return min_points_;
  }

  /// @brief Get the minimum number of points.
  /// @return Points a segment needs to be sampled
  int minPoints() const { return min_points_; }

  /// @brief Set the minimum number of points.
  /// @param mp Points a segment needs to be sampled
  void minPoints(int mp) { min_points_ = mp; }

  /// @brief Get the name of this sampler.
  /// @return "uniform"
  std::string name() const override { return "uniform"; }

 private:
  void processImpl(const index_type* beg, const index_type* end, int cols, int flags = ES_NONE) override {
    const int size = static_cast<int>(end - beg);
    // an empty segment has no point to sample, whatever the minimum
    if (size == 0 || size < min_points_) return;

    const size_t start = points_.size();
    const int steps = std::max(size / dist_, 1);
    const float dsize = static_cast<float>(size) / static_cast<float>(steps);

    // walk through segment accessing every 'dsize' point
    int pos = 0;
    for (int i = 0; i < steps; ++i) {
      pos = static_cast<int>(static_cast<float>(i) * dsize);
      points_.push_back(IndexConvert<PT>::toPoint(beg[pos], cols));
    }

    // add last point in segment only if not closed, and not sampled yet
    if (!(flags & ES_CLOSED) && pos != size - 1) points_.push_back(IndexConvert<PT>::toPoint(*(end - 1), cols));

    segments_.push_back(EdgeSegment(start, points_.size(), flags));
  }
};

/// @brief Adaptive segment sampler using recursive splitting.
/// Recursively splits segments at points of maximum deviation from
/// the line between endpoints, similar to Douglas-Peucker simplification.
/// A part that ends on the point it starts from has no such line and counts as straight.
/// @tparam PT Point type for sampled output
template <class PT>
class AdaptiveSegmentSampler : public SegmentSampler<PT> {
  const index_type* data_;

  int max_dist_, min_points_, flags_, size_, cols_, last_;
  float err_dist_;

  using SegmentSampler<PT>::points_;
  using SegmentSampler<PT>::segments_;

  std::vector<cv::Point> tmpPoints_;

 public:
  /// @brief Not copied: the functors of the options are bound to this object.
  AdaptiveSegmentSampler(const AdaptiveSegmentSampler&) = delete;

  /// @brief Not assigned: the functors of the options are bound to this object.
  /// @return Nothing, as the operator is deleted.
  AdaptiveSegmentSampler& operator=(const AdaptiveSegmentSampler&) = delete;

  /// @brief Construct adaptive sampler with distance and error parameters.
  /// @param md Sampling distance along a straight part, or 0 to sample only its ends
  /// @param mp Minimum number of points for a valid segment
  /// @param err Error distance threshold for recursive splitting
  AdaptiveSegmentSampler(int md = 100, int mp = 15, float err = 2)
      : data_(nullptr),
        max_dist_(md),
        min_points_(mp),
        flags_(ES_NONE),
        size_(0),
        cols_(0),
        last_(-1),
        err_dist_(std::max(err, 0.0F)),
        tmpPoints_() {
    this->add("max_dist", std::bind(&AdaptiveSegmentSampler<PT>::valueMaxDistance, this, std::placeholders::_1),
              "Maximal sampling distance.");
    this->add("min_points", std::bind(&AdaptiveSegmentSampler<PT>::valueMinPoints, this, std::placeholders::_1),
              "Minimum number of points.");
    this->add("err_dist", std::bind(&AdaptiveSegmentSampler<PT>::valueErrorDistance, this, std::placeholders::_1),
              "Error distance for adaptive splitting.");
  }

  /// @brief Get or set the sampling distance through the ValueManager interface.
  /// @param d New distance, or NAV to only read it
  /// @return Current sampling distance along a straight part
  Value valueMaxDistance(const Value& d = Value::NAV()) {
    if (d.type()) maxDistance(d.getInt());
    return max_dist_;
  }

  /// @brief Get the sampling distance along a straight part.
  /// @return Points between two samples, or 0 when only the ends are sampled
  int maxDistance() const { return max_dist_; }

  /// @brief Set the sampling distance along a straight part.
  /// @param d Points between two samples, or 0 to sample only the ends
  void maxDistance(int d) { max_dist_ = d; }

  /// @brief Get or set the minimum number of points through the ValueManager interface.
  /// @param mp New minimum, or NAV to only read it
  /// @return Current minimum number of points
  Value valueMinPoints(const Value& mp = Value::NAV()) {
    if (mp.type()) minPoints(mp.getInt());
    return min_points_;
  }

  /// @brief Get the minimum number of points.
  /// @return Points a segment needs to be sampled
  int minPoints() const { return min_points_; }

  /// @brief Set the minimum number of points.
  /// @param mp Points a segment needs to be sampled
  void minPoints(int mp) { min_points_ = mp; }

  /// @brief Get or set the error distance through the ValueManager interface.
  /// @param d New error distance, or NAV to only read it
  /// @return Current error distance
  Value valueErrorDistance(const Value& d = Value::NAV()) {
    if (d.type()) errorDistance(d.getFloat());
    return err_dist_;
  }

  /// @brief Get the error distance.
  /// @return Distance from the line between its ends at which a part is split
  float errorDistance() const { return err_dist_; }

  /// @brief Set the error distance.
  /// @param d Distance from the line between its ends at which a part is split; a negative one sets 0
  void errorDistance(float d) { err_dist_ = std::max(d, 0.0F); }

  /// @brief Get the name of this sampler.
  /// @return "adaptive"
  std::string name() const override { return "adaptive"; }

 private:
  void processImpl(const index_type* beg, const index_type* end, int cols, int flags = ES_NONE) override {
    const int size = static_cast<int>(end - beg);
    // an empty segment has no point to sample, whatever the minimum
    if (size == 0 || size < min_points_) return;
    flags_ = flags;
    size_ = size;
    data_ = beg;
    cols_ = cols;
    last_ = -1;
    const size_t start = points_.size();
    tmpPoints_.resize(static_cast<size_t>(size));
    IndexConvert<cv::Point>::toPoint(beg, end, tmpPoints_.data(), cols);
    append(0);
    search(0, size);
    segments_.push_back(EdgeSegment(start, points_.size(), flags));
  }

  // sample the point at a position in the segment, unless it was sampled just before
  void append(int pos) {
    if (pos == last_) return;
    last_ = pos;
    points_.push_back(IndexConvert<PT>::toPoint(data_[pos], cols_));
  }

  // sample the last point of a part, unless it closes the segment
  void appendLast(int send) {
    if (!(send == size_ && (flags_ & ES_CLOSED))) append(send - 1);
  }

  // recursive solution
  void search(int sbeg, int send) {
    const int s = send - sbeg;

    if (static_cast<float>(s) < 2 * err_dist_) {
      appendLast(send);
      return;
    }

    const cv::Point* pts = tmpPoints_.data();
    const cv::Point first = pts[sbeg];
    // get normal of the line through both ends
    const cv::Point dir = pts[send - 1] - first, n(-dir.y, dir.x);

    int max_point = sbeg, max_h = 0, max_count = 0;
    bool no_gap = true;
    for (int i = sbeg + 1; i < send - 1; ++i) {
      const int h = std::abs(n.dot(pts[i] - first));
      if (h > max_h) {
        max_h = h;
        max_point = i;
        max_count = 0;
        no_gap = true;
        continue;
      }
      if (h == max_h && no_gap)
        ++max_count;
      else
        no_gap = false;
    }

    if (static_cast<float>(max_h) > err_dist_ * l2_norm<float>(n)) {
      int max_end = max_point;

      if (max_count != 0) {
        // corner / center check
        max_end += max_count;
        if (sbeg + 3 > max_point) {
          max_end = max_point;
        } else if (max_end + 4 > send) {
          max_point = max_end;
        } else {
          const float mdir = direction(pts[max_end] - pts[max_point]);
          const float bdir = direction(pts[max_point - 1] - pts[max_point - 3]);
          const float edir = direction(pts[max_end + 3] - pts[max_end + 1]);
          const int mbdiff = static_cast<int>(mdir - bdir + 360) % 180;
          const int mediff = static_cast<int>(mdir - edir + 360) % 180;

          if (mbdiff < 45 && mediff < 45) {
            max_point += max_count / 2;
            max_end = max_point + (max_count % 2);
          } else if (mbdiff > mediff) {
            max_end = max_point + (max_count == 1 && mediff > 45);
          } else {
            max_point = max_end - (max_count == 1 && mbdiff > 45);
          }
        }
      }

      search(sbeg, max_point + 1);
      search(max_end, send);
    } else {
      if (max_dist_ > 0 && s > max_dist_) {
        const int steps = s / max_dist_;
        const float dsize = static_cast<float>(s) / static_cast<float>(steps);

        // walk through segment accessing every 'dsize' point
        for (int i = 1; i < steps; ++i) append(sbeg + static_cast<int>(static_cast<float>(i) * dsize));
      }
      appendLast(send);
    }
  }

  static float direction(const cv::Point& p) { return cv::fastAtan2(static_cast<float>(p.y), static_cast<float>(p.x)); }
};

}  // namespace lsfm
