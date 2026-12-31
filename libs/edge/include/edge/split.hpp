//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file split.hpp
/// @brief Line segment splitting and breaking algorithms.
/// Provides methods to subdivide and break edge segments at high-curvature points
/// to improve geometric accuracy and line fitting quality.

#pragma once

#include <edge/edge_segment.hpp>
#include <edge/edge_source.hpp>
#include <edge/fit.hpp>
#include <utility/check.hpp>

#include <cstddef>

namespace lsfm {
/// @brief Ramer-Douglas-Peucker line segment splitter.
/// Recursively splits edge segments at points of maximum deviation from
/// the baseline. Optionally merges ill-formed splits caused by poorly
/// chosen baselines.
/// @tparam FT Floating-point type for distance calculations
/// @tparam PT Point type (default: Vec2i)
/// @tparam MERGE Whether to apply post-processing merge step (default: true)
template <class FT, class PT = Vec2i, bool MERGE = true>
class RamerSplit : public ValueManager {
  FT dist_;
  int min_len_;

  void init() {
    this->add("split_error_distance", std::bind(&RamerSplit<FT, PT, MERGE>::valueDistance, this, std::placeholders::_1),
              "Error distance.");
    this->add("split_min_length", std::bind(&RamerSplit<FT, PT, MERGE>::valueMinLength, this, std::placeholders::_1),
              "Minimal length (number of pixels).");
  }

 public:
  /// @brief Floating-point type of the distance calculations.
  typedef FT float_type;

  /// @brief Point type.
  typedef PT point_type;

  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Construct a Ramer-Douglas-Peucker splitter.
  ///
  /// @param dist Largest distance in pixels a point may have from the chord of its segment before it is split, 0 or
  /// more
  /// @param minp Minimum segment length in points; shorter segments and pieces are dropped
  /// @throws cv::Exception If @p dist is negative or not a number.
  RamerSplit(FT dist = 2, int minp = 2) : dist_(checkAtLeast("split_error_distance", dist, FT(0))), min_len_(minp) {
    init();
  }

  /// @brief Construct from option name-value pairs.
  /// @param options Option values for configuration
  RamerSplit(const ValueManager::NameValueVector& options) : dist_(2), min_len_(2) {
    init();
    this->value(options);
  }

  /// @brief Construct from option initializer list.
  /// @param options Option values for configuration
  RamerSplit(ValueManager::InitializerList options) : dist_(2), min_len_(2) {
    init();
    this->value(options);
  }

  /// @brief Get or set the error distance as a Value, the accessor behind the option "split_error_distance".
  ///
  /// @param d New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueDistance(const Value& d = Value::NAV()) {
    if (d.type()) distance(d.get<FT>());
    return dist_;
  }

  /// @brief Get the maximum distance of a point to its line.
  /// @return Distance in pixels
  FT distance() const { return dist_; }

  /// @brief Set the maximum distance of a point to its line.
  /// @param d Distance in pixels, 0 or more
  /// @throws cv::Exception If the value is negative or not a number.
  void distance(FT d) { dist_ = checkAtLeast("split_error_distance", d, FT(0)); }

  /// @brief Get or set the minimum length as a Value, the accessor behind the option "split_min_length".
  ///
  /// @param p New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueMinLength(const Value& p = Value::NAV()) {
    if (p.type()) minLength(p.getInt());
    return min_len_;
  }

  /// @brief Get the minimum segment length.
  ///
  /// @return Number of points
  int minLength() const { return min_len_; }

  /// @brief Set the minimum segment length.
  ///
  /// The value is not checked.
  ///
  /// @param p Number of points
  void minLength(int p) { min_len_ = p; }

  /// @brief Do nothing; this splitter needs no image data.
  ///
  /// The method exists so that all splitters can be set up the same way.
  ///
  /// @tparam GRAD Gradient type
  /// @tparam NMS Non-maximum suppression type
  /// @param grad Gradient result, ignored
  /// @param nms Non-maximum suppression result, ignored
  template <class GRAD, class NMS>
  void setup(const GRAD& grad, const NMS& nms) {
    static_cast<void>(grad);
    static_cast<void>(nms);
  }

  /// @brief Do nothing; this splitter needs no image data.
  void setup(const EdgeSourceI&) {}

  /// @brief Split edge segments at the points that lie furthest from their chords.
  ///
  /// With MERGE, neighboring pieces of one input segment are joined again where the point between them lies within the
  /// error distance of the joint chord. An output segment normally has the index of its input segment in @p in as id.
  ///
  /// @param in Segments to split, ranges into @p points
  /// @param points Edge points the segments refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(in.size() * 3);
    int id = 0;
    if (MERGE) {
      EdgeSegmentVector tmp;
      tmp.reserve(20);
      for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) {
        tmp.clear();
        applyD(seg, points, tmp, id++);
        merge(tmp, points, out);
      });
    } else
      for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyD(seg, points, out, id++); });
  }

  /// @brief Split the segments of an edge segment detector.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its segments() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void apply(const EsdBase<DT, PT>& in, EdgeSegmentVector& out) const {
    apply(in.segments(), in.points(), out);
  }

  /// @brief Split the segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; only its segments() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void apply(const EsdBase<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.segments(), points, out);
  }

  /// @brief Split a single edge segment, with the merge step if MERGE is set.
  ///
  /// @param seg Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id = 0) const {
    out.clear();
    if (MERGE) {
      EdgeSegmentVector tmp;
      tmp.reserve(20);
      applyD(seg, points, tmp, id);
      merge(tmp, points, out);
    } else
      applyD(seg, points, out, id);
  }

  /// @brief Split a segment recursively and append the pieces, without the merge step.
  ///
  /// A segment with fewer points than minLength() is dropped. One with fewer points than twice distance() is appended
  /// unchanged, with its own flags and id, so such a piece of a split segment has id 0 instead of @p id. Otherwise the
  /// segment is split where a point lies further than distance() from the chord between its end points. Of the flags
  /// only ES_REVERSE is kept.
  ///
  /// @param seg Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, appended to
  /// @param id Id for the output segments
  void applyD(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id) const {
    size_t beg = seg.begin(), end = seg.end(), s = end - beg;
    if (s < static_cast<size_t>(min_len_)) return;

    if (static_cast<float_type>(s) < 2 * dist_) {
      out.push_back(seg);
      return;
    }

    size_t max_point = seg.begin();
    size_t max_count = 0;

    const PT& first = points[beg];
    bool no_gap = true;
    // get direction of line
    PT n = points[end - 1] - first, a;
    // get normal
    FT max_h = 0, h;
    set(n, -getY(n), getX(n));
    ++beg;

    for (; beg != end; ++beg) {
      a = points[beg] - first;
      h = static_cast<FT>(std::abs(getX(n) * getX(a) + getY(n) * getY(a)));
      if (h > max_h) {
        max_h = h;
        max_point = static_cast<size_t>(beg);
        max_count = 0;
        no_gap = true;
        continue;
      }
      if (h == max_h && no_gap)
        ++max_count;
      else
        no_gap = false;
    }

    if (max_h > dist_ * l2_norm<FT>(n)) {
      size_t max_end = max_point;

      if (max_count != 0) {
        // corner / center check
        max_end += max_count;
        if (seg.begin() + 3 > max_point) {
          max_end = max_point;
        } else if (max_end + 4 > seg.end()) {
          max_point = max_end;
        } else {
          PT tmp = points[max_end] - points[max_point];
          float mdir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
          tmp = points[max_point - 1] - points[max_point - 3];
          float bdir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
          tmp = points[max_end + 3] - points[max_end + 1];
          float edir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
          int mbdiff = static_cast<int>(mdir - bdir + 360) % 180;
          int mediff = static_cast<int>(mdir - edir + 360) % 180;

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

      applyD(EdgeSegment(seg.begin(), max_point + 1, seg.flags() & ES_REVERSE), points, out, id);
      applyD(EdgeSegment(max_end, seg.end(), seg.flags() & ES_REVERSE), points, out, id);
    } else
      out.push_back(EdgeSegment(seg.begin(), seg.end(), seg.flags() & ES_REVERSE, id));
  }

  /// @brief Split segments that consist of units, only at unit boundaries.
  ///
  /// No merge step runs. The output segments of the n-th input segment have id n, counted from 1.
  ///
  /// @param in Segments to split, ranges into @p units
  /// @param units Parts of the segments, for example patterns, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(units.size());
    int id = 0;
    for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyD(seg, units, points, out, ++id); });
  }

  /// @brief Split a single segment that consists of units.
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& seg,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out,
                    int id = 0) const {
    out.clear();
    applyD(seg, units, points, out, id);
  }

  /// @brief Split the pattern segments of a pattern detector, only at pattern boundaries.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its patternSegments(), patterns() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void applyP(const EsdBasePattern<DT, PT>& in, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), in.points(), out);
  }

  /// @brief Split the pattern segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; its patternSegments() and patterns() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void applyP(const EsdBasePattern<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), points, out);
  }

  /// @brief Split a segment of units recursively and append the pieces.
  ///
  /// A segment of one unit is kept if that unit has at least minLength() points. Longer segments are split at a unit
  /// boundary while a unit end point lies further than distance() from the chord; their pieces are not checked against
  /// minLength().
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points, appended to
  /// @param id Id for the output segments
  void applyD(const EdgeSegment& seg,
              const EdgeSegmentVector& units,
              const PointVector& points,
              EdgeSegmentVector& out,
              int id) const {
    size_t beg = seg.begin(), end = seg.end(), max_pos = 0, s = seg.size();
    if (s < 2) {
      if (s != 0 && units[beg].size() >= static_cast<size_t>(min_len_))
        out.push_back(EdgeSegment(units[beg].begin(), units[beg].end(), seg.flags() & ES_REVERSE, id));
      return;
    }

    const PT& first = points[units[beg].begin()];

    // get direction of line
    PT n = points[units[end - 1].end() - 1] - first, a = points[units[beg].end() - 1] - first, b;
    // get normal
    FT max_h = 0, h;
    set(n, -getY(n), getX(n));
    ++beg;

    for (; beg != end; ++beg) {
      h = static_cast<FT>(std::abs(getX(n) * getX(a) + getY(n) * getY(a)));
      if (h > max_h) {
        max_h = h;
        max_pos = beg;
        a = points[units[beg].end() - 1] - first;
        continue;
      }
      a = points[units[beg].end() - 1] - first;
      b = points[units[beg].begin()] - first;
      h = static_cast<FT>(std::abs(getX(n) * getX(b) + getY(n) * getY(b)));
      if (h > max_h) {
        max_h = h;
        max_pos = beg;
      }
    }

    if (max_h > dist_ * l2_norm<FT>(n)) {
      applyD(EdgeSegment(seg.begin(), max_pos, seg.flags()), units, points, out, id);
      applyD(EdgeSegment(max_pos, seg.end(), seg.flags()), units, points, out, id);
    } else
      out.push_back(EdgeSegment(units[seg.begin()].begin(), units[seg.end() - 1].end(), seg.flags() & ES_REVERSE, id));
  }

 private:
  void merge(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out) const {
    if (in.size() < 2) {
      if (!in.empty()) out.push_back(in[0]);
      return;
    }

    EdgeSegmentVector::const_iterator beg = in.begin(), end = in.end() - 1;

    PT n, a, b, d;
    FT max_h = 0;
    for (; beg < end; ++beg) {
      if (static_cast<float_type>(beg->size()) < dist_) {
        out.push_back(*beg);
        continue;
      }

      d = points[beg->begin()];
      n = points[(beg + 1)->end() - 1] - d;
      set(n, -getY(n), getX(n));

      a = points[beg->end() - 1] - d;
      b = points[(beg + 1)->begin()] - d;
      d = a - b;

      if (static_cast<float_type>((beg + 1)->size()) < dist_ || std::abs(getX(d)) > 1 || std::abs(getY(d)) > 1) {
        out.push_back(*beg);
        ++beg;
        out.push_back(*beg);
        continue;
      }

      max_h = static_cast<FT>(std::abs(getX(n) * getX(a) + getY(n) * getY(a)));
      if (getX(d) != 0 || getY(d) != 0)
        max_h = std::max(max_h, static_cast<FT>(std::abs(getX(n) * getX(b) + getY(n) * getY(b))));
      if (max_h > dist_ * l2_norm<float_type>(n)) {
        out.push_back(*beg);
      } else {
        out.push_back(EdgeSegment(beg->begin(), (beg + 1)->end(), beg->flags() & ES_REVERSE, beg->id()));
        ++beg;
      }
    }
    if (beg == end) out.push_back(*beg);
  }
};

/// @brief Simple split check without relaxed threshold.
/// Tests whether the maximum deviation exceeds the distance threshold.
/// @tparam FT Floating-point type
/// @tparam PT Point type
template <class FT, class PT = Vec2i>
struct SimpleSplitCheck {
  /// @brief Floating-point type of the distances.
  typedef FT float_type;
  /// @brief Point type.
  typedef PT point_type;
  /// @brief Type of the largest magnitude; unused by this check.
  typedef int mat_type;
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Test a distance against the lower threshold alone.
  ///
  /// @param max_h Largest distance of a point to the chord, multiplied by @p norm
  /// @param norm Length of the chord's normal vector
  /// @param dist_low Distance threshold in pixels
  /// @param max_point Point with the largest distance, ignored
  /// @param first First point of the chord, ignored
  /// @param last Last point of the chord, ignored
  /// @param max_len Ignored
  /// @param dist_high Ignored
  /// @param mag_max Ignored
  /// @param data Ignored
  /// @return True if the segment should be split
  static inline bool check(FT max_h,
                           FT norm,
                           FT dist_low,
                           const PT& max_point,
                           const PT& first,
                           const PT& last,
                           FT max_len,
                           FT dist_high,
                           float_type mag_max,
                           const cv::Mat& data) {
    static_cast<void>(max_point);
    static_cast<void>(first);
    static_cast<void>(last);
    static_cast<void>(max_len);
    static_cast<void>(dist_high);
    static_cast<void>(mag_max);
    static_cast<void>(data);
    return max_h > dist_low * norm;
  }
};

/// @brief Extended split check with relaxed threshold based on local magnitude.
/// Uses a magnitude-dependent relaxation of the split threshold to prevent
/// splitting in poorly localized (low-contrast) areas.
/// @tparam FT Floating-point type
/// @tparam MT Magnitude element type
/// @tparam PT Point type
template <class FT, class MT, class PT = Vec2i>
struct ExtSplitCheck {
  /// @brief Floating-point type of the distances.
  typedef FT float_type;
  /// @brief Point type.
  typedef PT point_type;
  /// @brief Element type of the magnitude image.
  typedef MT mat_type;
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Test a distance against a threshold that grows where the edge is weak.
  ///
  /// A distance up to @p dist_low never splits. Above it, f1 is one minus the sum of the 3x3 magnitudes around
  /// @p max_point divided by @p mag_max, and f2 and f3 are the distances from @p max_point to the chord ends divided by
  /// @p max_len, each at most 1. The segment is split if the sum reaches @p mag_max, if @p dist_high is not above
  /// @p dist_low, or if the distance exceeds dist_low + (dist_high - dist_low) * cbrt(f1 * f2 * f3).
  ///
  /// @param max_h Largest distance of a point to the chord, multiplied by @p norm
  /// @param norm Length of the chord's normal vector
  /// @param dist_low Lower distance threshold in pixels
  /// @param max_point Point with the largest distance; must not lie on the image border
  /// @param first First point of the chord
  /// @param last Last point of the chord
  /// @param max_len Length from which a part of the chord gets the full relaxation
  /// @param dist_high Upper distance threshold in pixels
  /// @param mag_max Value the sum of the 3x3 magnitudes is divided by
  /// @param data Magnitude image with element type MT, stored continuously
  /// @return True if the segment should be split
  static inline bool check(FT max_h,
                           FT norm,
                           FT dist_low,
                           const PT& max_point,
                           const PT& first,
                           const PT& last,
                           FT max_len,
                           FT dist_high,
                           float_type mag_max,
                           const cv::Mat& data) {
    if (max_h <= dist_low * norm) return false;

    FT add = dist_high - dist_low;
    if (add <= 0) return true;

    // get mean magnitude of area
    const MT* pmag = &data.at<MT>(getY(max_point) - 1, getX(max_point) - 1);
    const std::ptrdiff_t row = static_cast<std::ptrdiff_t>(data.step1());
    FT f1 = static_cast<FT>(pmag[0] + pmag[1] + pmag[2] + pmag[row] + pmag[row + 1] + pmag[row + 2] + pmag[2 * row] +
                            pmag[2 * row + 1] + pmag[2 * row + 2]) /
            static_cast<FT>(mag_max);
    // if signal is strong, split
    if (f1 >= 1) return true;

    // get length of line parts -> long parts with less significant magnitude will get more error tolerance up to max
    // distance
    f1 = 1 - f1;
    FT f2 = l2_norm<FT, PT>(first - max_point) / max_len;
    if (f2 > 1) f2 = 1;
    FT f3 = l2_norm<FT, PT>(last - max_point) / max_len;
    if (f3 > 1) f3 = 1;
    return (max_h > (dist_low + add * std::cbrt(f1 * f2 * f3)) * norm);
  }
};

/// @brief No-op merge policy: does not merge after splitting.
/// @tparam ST Split check type
template <class ST>
struct NoMerge {
  /// @brief Split check of the policy.
  typedef ST SplitCheck;
  /// @brief Floating-point type of the distances.
  typedef typename SplitCheck::float_type float_type;
  /// @brief Point type.
  typedef typename SplitCheck::point_type point_type;
  /// @brief Type of the largest magnitude.
  typedef typename SplitCheck::mat_type mat_type;
  /// @brief Vector of points.
  typedef typename SplitCheck::PointVector PointVector;

  /// @brief Append all pieces unchanged.
  ///
  /// @param in Pieces of one split segment
  /// @param points Ignored
  /// @param out Output segments, appended to
  /// @param max_len Ignored
  /// @param dist_low Ignored
  /// @param dist_high Ignored
  /// @param mag_max Ignored
  /// @param data Ignored
  static inline void apply(const EdgeSegmentVector& in,
                           const PointVector& points,
                           EdgeSegmentVector& out,
                           float_type max_len,
                           float_type dist_low,
                           float_type dist_high,
                           float_type mag_max,
                           const cv::Mat& data) {
    static_cast<void>(points);
    static_cast<void>(max_len);
    static_cast<void>(dist_low);
    static_cast<void>(dist_high);
    static_cast<void>(mag_max);
    static_cast<void>(data);
    out.insert(out.end(), in.begin(), in.end());
  }
};

/// @brief Simple merge policy: merges adjacent sub-segments when the split
/// point was not significant.
/// @tparam ST Split check type
template <class ST>
struct SimpleMerge {
  /// @brief Split check of the policy.
  typedef ST SplitCheck;
  /// @brief Floating-point type of the distances.
  typedef typename SplitCheck::float_type float_type;
  /// @brief Point type.
  typedef typename SplitCheck::point_type point_type;
  /// @brief Type of the largest magnitude.
  typedef typename SplitCheck::mat_type mat_type;
  /// @brief Vector of points.
  typedef typename SplitCheck::PointVector PointVector;

  /// @brief Append the pieces and join neighbors that the split check does not separate.
  ///
  /// Two neighboring pieces are joined if both have at least @p dist_low points, their facing end points are at most
  /// one pixel apart in x and in y, and the split check rejects a split of the joint chord at those points. A joined
  /// segment takes the id and the ES_REVERSE flag of the first piece and is not joined again.
  ///
  /// @param in Pieces of one split segment, in order
  /// @param points Edge points the pieces refer to
  /// @param out Output segments, appended to
  /// @param max_len Passed to the split check
  /// @param dist_low Lower distance threshold in pixels, passed to the split check
  /// @param dist_high Passed to the split check
  /// @param mag_max Passed to the split check
  /// @param data Magnitude image, passed to the split check
  static void apply(const EdgeSegmentVector& in,
                    const PointVector& points,
                    EdgeSegmentVector& out,
                    float_type max_len,
                    float_type dist_low,
                    float_type dist_high,
                    float_type mag_max,
                    const cv::Mat& data) {
    if (in.size() < 2) {
      if (!in.empty()) out.push_back(in[0]);
      return;
    }

    EdgeSegmentVector::const_iterator beg = in.begin(), end = in.end() - 1;

    point_type n, a, b, d, max_point;
    float_type max_h = 0, tmp;
    for (; beg < end; ++beg) {
      if (static_cast<float_type>(beg->size()) < dist_low) {
        out.push_back(*beg);
        continue;
      }


      const point_type& first = points[beg->begin()];
      const point_type& last = points[(beg + 1)->end() - 1];
      n = last - first;
      set(n, -getY(n), getX(n));

      a = points[beg->end() - 1] - first;
      b = points[(beg + 1)->begin()] - first;

      d = a - b;

      if (static_cast<float_type>((beg + 1)->size()) < dist_low || std::abs(getX(d)) > 1 || std::abs(getY(d)) > 1) {
        out.push_back(*beg);
        ++beg;
        out.push_back(*beg);
        continue;
      }

      max_h = static_cast<float_type>(std::abs(getX(n) * getX(a) + getY(n) * getY(a)));
      max_point = points[beg->end() - 1];
      if (getX(d) != 0 || getY(d) != 0) {
        tmp = static_cast<float_type>(std::abs(getX(n) * getX(b) + getY(n) * getY(b)));
        if (tmp > max_h) {
          max_h = tmp;
          max_point = points[(beg + 1)->begin()];
        }
      }

      if (SplitCheck::check(max_h, l2_norm<float_type>(n), dist_low, max_point, first, last, max_len, dist_high,
                            mag_max, data)) {
        out.push_back(*beg);
      } else {
        out.push_back(EdgeSegment(beg->begin(), (beg + 1)->end(), beg->flags() & ES_REVERSE, beg->id()));
        ++beg;
      }
    }
    if (beg == end) out.push_back(*beg);
  }
};

/// @brief Extended Ramer-Douglas-Peucker split with customizable merge and check.
/// Allows configuring relaxed thresholds, magnitude-aware split checks, and
/// post-split merge strategies via template policies.
/// @tparam MT Merge policy type (e.g., SimpleMerge, NoMerge)
template <class MT>
class ExtRamerSplit : public ValueManager {
 public:
  /// @brief Merge policy.
  typedef MT Merge;
  /// @brief Split check of the merge policy.
  typedef typename Merge::SplitCheck SplitCheck;
  /// @brief Floating-point type of the distances.
  typedef typename SplitCheck::float_type float_type;
  /// @brief Point type.
  typedef typename SplitCheck::point_type point_type;
  /// @brief Type of the largest magnitude.
  typedef typename SplitCheck::mat_type mat_type;
  /// @brief Vector of points.
  typedef typename SplitCheck::PointVector PointVector;

 private:
  float_type dist_low_, dist_high_, max_len_;
  int min_len_;
  float_type mag_max_;
  cv::Mat mag_;

  void init() {
    this->add("split_error_distance", std::bind(&ExtRamerSplit<MT>::valueDistanceLow, this, std::placeholders::_1),
              "Lower error distance.");
    this->add("split_min_length", std::bind(&ExtRamerSplit<MT>::valueMinLength, this, std::placeholders::_1),
              "Minimal length (number of pixels).");
    this->add("split_high_error_distance",
              std::bind(&ExtRamerSplit<MT>::valueDistanceHigh, this, std::placeholders::_1), "Upper error distance.");
  }

 public:
  /// @brief Construct an extended Ramer-Douglas-Peucker splitter.
  ///
  /// @param dist_low Lower distance threshold in pixels, 0 or more
  /// @param minp Minimum segment length in points; shorter segments and pieces are dropped
  /// @param dist_high Upper distance threshold in pixels that ExtSplitCheck relaxes up to; not checked
  /// @throws cv::Exception If @p dist_low is negative or not a number.
  ExtRamerSplit(float_type dist_low = 2, int minp = 2, float_type dist_high = 6)
      : dist_low_(checkAtLeast("split_error_distance", dist_low, float_type(0))),
        dist_high_(dist_high),
        max_len_(0),
        min_len_(minp),
        mag_max_(0),
        mag_() {
    init();
  }

  /// @brief Construct from option name-value pairs.
  ///
  /// @param options Values for "split_error_distance", "split_min_length" and "split_high_error_distance"; the others
  /// keep their defaults
  ExtRamerSplit(const ValueManager::NameValueVector& options)
      : dist_low_(2), dist_high_(6), max_len_(0), min_len_(2), mag_max_(0), mag_() {
    init();
    this->value(options);
  }

  /// @brief Construct from an option initializer list.
  ///
  /// @param options Values for "split_error_distance", "split_min_length" and "split_high_error_distance"; the others
  /// keep their defaults
  ExtRamerSplit(ValueManager::InitializerList options)
      : dist_low_(2), dist_high_(6), max_len_(0), min_len_(2), mag_max_(0), mag_() {
    init();
    this->value(options);
  }

  /// @brief Get or set the lower error distance as a Value, the accessor behind the option "split_error_distance".
  ///
  /// @param d New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueDistanceLow(const Value& d = Value::NAV()) {
    if (d.type()) distanceLow(d.get<float_type>());
    return dist_low_;
  }

  /// @brief Get the lower distance of a point to its line.
  /// @return Distance in pixels
  float_type distanceLow() const { return dist_low_; }

  /// @brief Set the lower distance of a point to its line.
  /// @param d Distance in pixels, 0 or more
  /// @throws cv::Exception If the value is negative or not a number.
  void distanceLow(float_type d) { dist_low_ = checkAtLeast("split_error_distance", d, float_type(0)); }

  /// @brief Get or set the upper error distance as a Value, the accessor behind the option "split_high_error_distance".
  ///
  /// @param d New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueDistanceHigh(const Value& d = Value::NAV()) {
    if (d.type()) distanceHigh(d.get<float_type>());
    return dist_high_;
  }

  /// @brief Get the upper distance of a point to its line.
  ///
  /// @return Distance in pixels
  float_type distanceHigh() const { return dist_high_; }

  /// @brief Set the upper distance of a point to its line.
  ///
  /// The value is not checked.
  ///
  /// @param d Distance in pixels
  void distanceHigh(float_type d) { dist_high_ = d; }

  /// @brief Set both distances of a point to its line.
  /// @param low Lower distance in pixels, 0 or more
  /// @param high Upper distance in pixels
  /// @throws cv::Exception If the lower distance is negative or not a number.
  void distance(float_type low, float_type high) {
    distanceLow(low);
    dist_high_ = high;
  }

  /// @brief Get or set the minimum length as a Value, the accessor behind the option "split_min_length".
  ///
  /// @param p New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueMinLength(const Value& p = Value::NAV()) {
    if (p.type()) minLength(p.getInt());
    return min_len_;
  }

  /// @brief Get the minimum segment length.
  ///
  /// @return Number of points
  int minLength() const { return min_len_; }

  /// @brief Set the minimum segment length.
  ///
  /// The value is not checked.
  ///
  /// @param p Number of points
  void minLength(int p) { min_len_ = p; }

  /// @brief Take the magnitude data the split check needs from a gradient and an NMS result.
  ///
  /// Call it before apply() when the split check reads magnitudes. The magnitude image is shared, not copied. The
  /// magnitude maximum is set to 7 times nms.magMax(), converted to mat_type, and the relaxation length to a third of
  /// the image diagonal.
  ///
  /// @tparam GRAD Gradient type with magnitude()
  /// @tparam NMS Non-maximum suppression type with magMax()
  /// @param grad Gradient result
  /// @param nms Non-maximum suppression result
  template <class GRAD, class NMS>
  void setup(const GRAD& grad, const NMS& nms) {
    mag_ = grad.magnitude();
    mag_max_ = static_cast<float_type>(nms.magMax()) * 7;  // * 0.75 * 9; //*9 normalize sum
    max_len_ = l2_norm<float_type>(point_type(mag_.cols, mag_.rows)) / 3;
  }

  /// @brief Take the magnitude data the split check needs from an edge source.
  ///
  /// As the other overload, with esource.magnitude() and esource.magnitudeMax().
  ///
  /// @param esource Edge source that has processed an image
  void setup(const EdgeSourceI& esource) {
    mag_ = esource.magnitude();
    mag_max_ = static_cast<float_type>(esource.magnitudeMax() * 7);  // * 0.75 * 9; //*9 normalize sum
    max_len_ = l2_norm<float_type>(point_type(mag_.cols, mag_.rows)) / 3;
  }

  /// @brief Split edge segments and run the merge policy on the pieces of each one.
  ///
  /// An output segment normally has the index of its input segment in @p in as id.
  ///
  /// @param in Segments to split, ranges into @p points
  /// @param points Edge points the segments refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(in.size() * 3);
    int id = 0;
    for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) {
      EdgeSegmentVector tmp;
      tmp.reserve(20);
      applyD(seg, points, tmp, id++);
      Merge::apply(tmp, points, out, max_len_, dist_low_, dist_high_, mag_max_, mag_);
    });
  }

  /// @brief Split the segments of an edge segment detector.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its segments() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void apply(const EsdBase<DT, point_type>& in, EdgeSegmentVector& out) const {
    apply(in.segments(), in.points(), out);
  }

  /// @brief Split the segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; only its segments() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void apply(const EsdBase<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.segments(), points, out);
  }

  /// @brief Split a single edge segment and run the merge policy on the pieces.
  ///
  /// @param in Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& in, const PointVector& points, EdgeSegmentVector& out, int id = 0) const {
    out.clear();
    EdgeSegmentVector tmp;
    tmp.reserve(20);
    applyD(in, points, tmp, id);
    Merge::apply(tmp, points, out, max_len_, dist_low_, dist_high_, mag_max_, mag_);
  }

  /// @brief Split a segment recursively and append the pieces, without the merge policy.
  ///
  /// A segment with fewer points than minLength() is dropped. One with fewer points than twice distanceLow() is
  /// appended unchanged, with its own flags and id, so such a piece of a split segment has id 0 instead of @p id.
  /// Otherwise the split check decides at the point furthest from the chord between the end points. Of the flags only
  /// ES_REVERSE is kept.
  ///
  /// @param seg Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, appended to
  /// @param id Id for the output segments
  inline void applyD(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id) const {
    size_t beg = seg.begin(), end = seg.end(), s = end - beg;
    if (s < static_cast<size_t>(min_len_)) return;

    if (static_cast<float_type>(s) < 2 * dist_low_) {
      out.push_back(seg);
      return;
    }

    size_t max_point = 0, max_count = 0;

    const point_type& first = points[beg];
    const point_type& last = points[end - 1];
    bool no_gap = true;
    // get direction of line
    point_type n = last - first, a;
    // get normal
    float_type max_h = 0, h;
    set(n, -getY(n), getX(n));
    ++beg;

    for (; beg != end; ++beg) {
      a = points[beg] - first;
      h = static_cast<float_type>(std::abs(getX(n) * getX(a) + getY(n) * getY(a)));
      if (h > max_h) {
        max_h = h;
        max_point = static_cast<size_t>(beg);
        max_count = 0;
        no_gap = true;
        continue;
      }
      if (h == max_h && no_gap)
        ++max_count;
      else
        no_gap = false;
    }

    if (SplitCheck::check(max_h, l2_norm<float_type>(n), dist_low_, points[max_point], first, last, max_len_,
                          dist_high_, mag_max_, mag_)) {
      size_t max_end = max_point;

      if (max_count != 0) {
        // corner / center check
        max_end += max_count;
        if (seg.begin() + 3 > max_point) {
          max_end = max_point;
        } else if (max_end + 4 > seg.end()) {
          max_point = max_end;
        } else {
          point_type tmp = points[max_end] - points[max_point];
          float mdir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
          tmp = points[max_point - 1] - points[max_point - 3];
          float bdir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
          tmp = points[max_end + 3] - points[max_end + 1];
          float edir = cv::fastAtan2(static_cast<float>(getY(tmp)), static_cast<float>(getX(tmp)));
          int mbdiff = static_cast<int>(mdir - bdir + 360) % 180;
          int mediff = static_cast<int>(mdir - edir + 360) % 180;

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

      applyD(EdgeSegment(seg.begin(), max_point + 1, seg.flags() & ES_REVERSE), points, out, id);
      applyD(EdgeSegment(max_end, seg.end(), seg.flags() & ES_REVERSE), points, out, id);
    } else
      out.push_back(EdgeSegment(seg.begin(), seg.end(), seg.flags() & ES_REVERSE, id));
  }

  /// @brief Split segments that consist of units, only at unit boundaries.
  ///
  /// The merge policy does not run. The output segments of the n-th input segment have id n, counted from 0.
  ///
  /// @param in Segments to split, ranges into @p units
  /// @param units Parts of the segments, for example patterns, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(units.size());
    int id = 0;
    for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyD(seg, units, points, out, id++); });
  }

  /// @brief Split a single segment that consists of units.
  ///
  /// @param in Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& in,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out,
                    int id = 0) const {
    out.clear();
    applyD(in, units, points, out, id);
  }

  /// @brief Split the pattern segments of a pattern detector, only at pattern boundaries.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its patternSegments(), patterns() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void applyP(const EsdBasePattern<DT, point_type>& in, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), in.points(), out);
  }

  /// @brief Split the pattern segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; its patternSegments() and patterns() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void applyP(const EsdBasePattern<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), points, out);
  }

  /// @brief Split a segment of units recursively and append the pieces.
  ///
  /// A segment of one unit is kept if that unit has at least minLength() points. For longer segments the split check
  /// decides at the unit end point furthest from the chord, and the split is at a unit boundary; their pieces are not
  /// checked against minLength().
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points, appended to
  /// @param id Id for the output segments
  void applyD(const EdgeSegment& seg,
              const EdgeSegmentVector& units,
              const PointVector& points,
              EdgeSegmentVector& out,
              int id) const {
    size_t beg = seg.begin(), end = seg.end(), max_pos = 0, s = seg.size();
    if (s < 2) {
      if (s != 0 && units[beg].size() >= static_cast<size_t>(min_len_))
        out.push_back(EdgeSegment(units[beg].begin(), units[beg].end(), seg.flags() & ES_REVERSE, id));
      return;
    }

    const point_type& first = points[units[beg].begin()];
    const point_type& last = points[units[end - 1].end() - 1];

    // get direction of line
    point_type n = last - first;
    point_type a = points[units[beg].end() - 1];
    point_type b = a;
    point_type max_point = first;
    point_type tmp;
    // get normal
    float_type max_h = 0, h;
    set(n, -getY(n), getX(n));
    ++beg;

    for (; beg != end; ++beg) {
      tmp = a - first;
      h = static_cast<float_type>(std::abs(getX(n) * getX(tmp) + getY(n) * getY(tmp)));
      if (h > max_h) {
        max_h = h;
        max_pos = static_cast<size_t>(beg);
        max_point = a;
        a = points[units[beg].end() - 1];
        continue;
      }
      a = points[units[beg].end() - 1];
      b = points[units[beg].begin()];
      tmp = b - first;
      h = static_cast<float_type>(std::abs(getX(n) * getX(tmp) + getY(n) * getY(tmp)));
      if (h > max_h) {
        max_h = h;
        max_pos = static_cast<size_t>(beg);
        max_point = b;
      }
    }

    if (SplitCheck::check(max_h, l2_norm<float_type>(n), dist_low_, max_point, first, last, max_len_, dist_high_,
                          mag_max_, mag_)) {
      applyD(EdgeSegment(seg.begin(), max_pos, seg.flags()), units, points, out, id);
      applyD(EdgeSegment(max_pos, seg.end(), seg.flags()), units, points, out, id);
    } else
      out.push_back(EdgeSegment(units[seg.begin()].begin(), units[seg.end() - 1].end(), seg.flags() & ES_REVERSE, id));
  }
};

/// @brief Perpendicular distance of a point to a line.
///
/// @tparam FT Floating-point type
/// @tparam PT Point type
/// @param line Line
/// @param point Point
/// @return Unsigned distance
template <class FT, class PT>
inline FT distanceCheck(const Line<FT>& line, const PT& point) {
  return std::abs(line.distance(static_cast<FT>(getX(point)), static_cast<FT>(getY(point))));
}

/// @brief Distance of a point to a line through the origin, scaled by the length of the normal.
///
/// @tparam FT Floating-point type
/// @tparam PT Point type
/// @param normal Normal of the line, of any length
/// @param point Point
/// @return Absolute dot product of @p normal and @p point
template <class FT, class PT>
inline FT distanceCheck(const Vec2<FT>& normal, const PT& point) {
  return std::abs(getX(normal) * static_cast<FT>(getX(point)) + getY(normal) * static_cast<FT>(getY(point)));
}

/// @brief Distance of a vector to a line through the origin, scaled by the length of the normal.
///
/// @tparam FT Floating-point type
/// @param normal Normal of the line, of any length
/// @param point Point
/// @return Absolute dot product of @p normal and @p point
template <class FT>
inline FT distanceCheck(const Vec2<FT>& normal, const Vec2<FT>& point) {
  return std::abs(getX(normal) * getX(point) + getY(normal) * getY(point));
}

/// @brief Distance of a point to a line given by a normal and a point, scaled by the length of the normal.
///
/// @tparam FT Floating-point type
/// @tparam PT Point type
/// @param normal Normal of the line, of any length
/// @param line_point Point on the line
/// @param point Point
/// @return Absolute dot product of @p normal and the offset of @p point from @p line_point
template <class FT, class PT>
inline FT distanceCheck(const Vec2<FT>& normal, const Vec2<FT>& line_point, const PT& point) {
  return distanceCheck(
      normal, Vec2<FT>(static_cast<FT>(getX(point)) - line_point.x(), static_cast<FT>(getY(point)) - line_point.y()));
}

/// @brief Check that every point lies within a distance, and stop soon after one that does not.
/// The ends of a window lie furthest from its line most often, so they are checked first. The points between them
/// are checked a block at a time: the compiler vectorizes such a block, but not a loop that can stop at every point.
/// @tparam PT Point type
/// @tparam FT Floating point type of a distance
/// @tparam DIST Type of the distance function
/// @param beg First point, before end
/// @param end End of the points
/// @param limit Largest distance allowed
/// @param distance Function that returns the distance of a point
/// @return True if no distance is above the limit
template <class PT, class FT, class DIST>
inline bool allWithin(const PT* beg, const PT* end, FT limit, const DIST& distance) {
  if (distance(*beg) > limit || distance(*(end - 1)) > limit) return false;
  constexpr std::ptrdiff_t BLOCK = 32;
  for (const PT* p = beg + 1; p < end - 1;) {
    const PT* stop = end - 1 - p > BLOCK ? p + BLOCK : end - 1;
    int over = 0;
    for (; p != stop; ++p) over += distance(*p) > limit ? 1 : 0;
    if (over != 0) return false;
  }
  return true;
}

/// @brief Line segment splitter that fits a line to a first window of points and extends it with that fit.
///
/// A window of minLength() points slides along a segment until all of them lie within distance() of their fitted line.
/// The following points are added while they stay within distance() of the same line, which is not fitted again, and
/// the rest of the segment is processed in the same way.
///
/// @tparam FT Floating-point type of the distance calculations
/// @tparam PT Point type
/// @tparam LINE_MODE True to fit a Line with a unit normal, false to fit a normal of any length and a centroid and to
/// scale the threshold instead
/// @tparam FIT Line fit with fit() and fit_unorm()
template <class FT, class PT = Vec2i, bool LINE_MODE = true, class FIT = EigenFit<FT, PT>>
class LeastSquareSplit : public ValueManager {
  FT dist_;
  int min_len_, mode_;

  void init() {
    this->add("split_error_distance",
              std::bind(&LeastSquareSplit<FT, PT, LINE_MODE, FIT>::valueDistance, this, std::placeholders::_1),
              "Error distance.");
    this->add("split_min_length",
              std::bind(&LeastSquareSplit<FT, PT, LINE_MODE, FIT>::valueMinLength, this, std::placeholders::_1),
              "Minimal length (number of pixels).");
  }

 public:
  /// @brief Floating-point type of the distance calculations.
  typedef FT float_type;
  /// @brief Point type.
  typedef PT point_type;
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Construct a splitter.
  ///
  /// @param dist Largest distance in pixels a point may have from the fitted line, 0 or more
  /// @param minp Number of points of the window a line is first fitted to, which is also the minimum segment length
  /// @throws cv::Exception If @p dist is negative or not a number.
  LeastSquareSplit(FT dist = 1, int minp = 15)
      : dist_(checkAtLeast("split_error_distance", dist, FT(0))), min_len_(minp), mode_(0) {
    init();
  }

  /// @brief Construct from option name-value pairs.
  ///
  /// @param options Values for "split_error_distance" and "split_min_length"; the others keep their defaults
  LeastSquareSplit(const ValueManager::NameValueVector& options) : dist_(1), min_len_(15), mode_(0) {
    init();
    this->value(options);
  }

  /// @brief Construct from an option initializer list.
  ///
  /// @param options Values for "split_error_distance" and "split_min_length"; the others keep their defaults
  LeastSquareSplit(ValueManager::InitializerList options) : dist_(1), min_len_(15), mode_(0) {
    init();
    this->value(options);
  }

  /// @brief Get or set the error distance as a Value, the accessor behind the option "split_error_distance".
  ///
  /// @param d New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueDistance(const Value& d = Value::NAV()) {
    if (d.type()) distance(d.get<FT>());
    return dist_;
  }

  /// @brief Get the maximum distance of a point to its line.
  /// @return Distance in pixels
  FT distance() const { return dist_; }

  /// @brief Set the maximum distance of a point to its line.
  /// @param d Distance in pixels, 0 or more
  /// @throws cv::Exception If the value is negative or not a number.
  void distance(FT d) { dist_ = checkAtLeast("split_error_distance", d, FT(0)); }

  /// @brief Get or set the minimum length as a Value, the accessor behind the option "split_min_length".
  ///
  /// @param p New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueMinLength(const Value& p = Value::NAV()) {
    if (p.type()) minLength(p.getInt());
    return min_len_;
  }

  /// @brief Get the minimum segment length.
  ///
  /// @return Number of points
  int minLength() const { return min_len_; }

  /// @brief Set the minimum segment length.
  ///
  /// The value is not checked.
  ///
  /// @param p Number of points
  void minLength(int p) { min_len_ = p; }

  /// @brief Get the LINE_MODE template argument.
  ///
  /// @return True if a Line is fitted
  static bool line_mode() { return LINE_MODE; }


  /// @brief Do nothing; this splitter needs no image data.
  ///
  /// The method exists so that all splitters can be set up the same way.
  ///
  /// @tparam GRAD Gradient type
  /// @tparam NMS Non-maximum suppression type
  /// @param grad Gradient result, ignored
  /// @param nms Non-maximum suppression result, ignored
  template <class GRAD, class NMS>
  void setup(const GRAD& grad, const NMS& nms) {
    static_cast<void>(grad);
    static_cast<void>(nms);
  }

  /// @brief Do nothing; this splitter needs no image data.
  void setup(const EdgeSourceI&) {}

  /// @brief Split edge segments into runs that stay close to a fitted line.
  ///
  /// An output segment has the index of its input segment in @p in as id. Points that fit no run are left out, so the
  /// output may not cover the input.
  ///
  /// @param in Segments to split, ranges into @p points
  /// @param points Edge points the segments refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(in.size() * 3);
    int id = 0;
    if (LINE_MODE) {
      for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyM1(seg, points, out, id++); });
    } else {
      for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyM2(seg, points, out, id++); });
    }
  }

  /// @brief Split a single edge segment.
  ///
  /// @param in Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& in, const PointVector& points, EdgeSegmentVector& out, int id = 0) const {
    out.clear();
    applyD(in, points, out, id);
  }

  /// @brief Split the segments of an edge segment detector.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its segments() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void apply(const EsdBase<DT, PT>& in, EdgeSegmentVector& out) const {
    apply(in.segments(), in.points(), out);
  }

  /// @brief Split the segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; only its segments() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void apply(const EsdBase<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.segments(), points, out);
  }

  /// @brief Split a segment and append the pieces.
  ///
  /// @param seg Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, appended to
  /// @param id Id for the output segments
  inline void applyD(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id) const {
    if (LINE_MODE)
      applyM1(seg, points, out, id);
    else
      applyM2(seg, points, out, id);
  }

  /// @brief Split segments that consist of units, only at unit boundaries.
  ///
  /// The output segments of the n-th input segment have id n, counted from 0.
  ///
  /// @param in Segments to split, ranges into @p units
  /// @param units Parts of the segments, for example patterns, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(units.size());
    int id = 0;
    if (LINE_MODE) {
      for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyM1(seg, units, points, out, id++); });
    } else {
      for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyM2(seg, units, points, out, id++); });
    }
  }

  /// @brief Split a single segment that consists of units.
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& seg,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out,
                    int id = 0) const {
    out.clear();
    applyD(seg, units, points, out, id);
  }

  /// @brief Split the pattern segments of a pattern detector, only at pattern boundaries.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its patternSegments(), patterns() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void applyP(const EsdBasePattern<DT, PT>& in, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), in.points(), out);
  }

  /// @brief Split the pattern segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; its patternSegments() and patterns() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void applyP(const EsdBasePattern<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), points, out);
  }

  /// @brief Split a segment of units and append the pieces.
  ///
  /// Units are collected until they hold minLength() points and are accepted if the first point and the unit end points
  /// lie within distance() of the fitted line; a single unit is taken as it is. Further units are added while their end
  /// point stays within distance().
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points, appended to
  /// @param id Id for the output segments
  inline void applyD(const EdgeSegment& seg,
                     const EdgeSegmentVector& units,
                     const PointVector& points,
                     EdgeSegmentVector& out,
                     int id) const {
    if (LINE_MODE)
      applyM1(seg, units, points, out, id);
    else
      applyM2(seg, units, points, out, id);
  }

 private:
  void applyM1(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id) const {
    const PT* pPoints = points.data();
    const PT* pbeg = nullptr;
    const PT* pend = nullptr;
    size_t beg = seg.begin(), end = seg.end();
    if (end - beg < static_cast<size_t>(min_len_)) return;
    // the last point where a window of min_len_ points can start
    const size_t last = end - static_cast<size_t>(min_len_);

    Line<FT> line;
    for (; beg <= last; ++beg) {
      pbeg = pPoints + beg;
      pend = pbeg + min_len_;

      FIT::fit(pbeg, pend, line);
      if (allWithin(pbeg, pend, dist_, [&](const PT& p) { return distanceCheck(line, p); })) break;
    }

    // nothing found
    if (beg > last) return;

    size_t end2 = beg + static_cast<size_t>(min_len_);

    // add points
    for (; end2 != end; ++end2) {
      if (distanceCheck(line, points[end2]) > dist_) break;
    }

    out.push_back(EdgeSegment(beg, end2, seg.flags() & ES_REVERSE, id));
    if (end2 != end) applyM1(EdgeSegment(end2, end, seg.flags() & ES_REVERSE), points, out, id);
  }

  void applyM2(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id) const {
    const PT* pPoints = points.data();
    const PT* pbeg;
    const PT* pend;
    size_t beg = seg.begin(), end = seg.end();
    if (end - beg < static_cast<size_t>(min_len_)) return;
    // the last point where a window of min_len_ points can start
    const size_t last = end - static_cast<size_t>(min_len_);

    Vec2<FT> normal = Vec2<FT>::Zero();
    Vec2<FT> centroid = Vec2<FT>::Zero();
    FT dist_norm = 0;
    for (; beg <= last; ++beg) {
      pbeg = pPoints + beg;
      pend = pbeg + min_len_;

      FIT::fit_unorm(pbeg, pend, getX(centroid), getY(centroid), getX(normal), getY(normal));
      dist_norm = dist_ * l2_norm<FT>(normal);
      if (allWithin(pbeg, pend, dist_norm, [&](const PT& p) { return distanceCheck(normal, centroid, p); })) break;
    }

    // nothing found
    if (beg > last) return;

    size_t end2 = beg + static_cast<size_t>(min_len_);

    // add points
    for (; end2 != end; ++end2) {
      if (distanceCheck(normal, centroid, points[end2]) > dist_norm) break;
    }

    out.push_back(EdgeSegment(beg, end2, seg.flags() & ES_REVERSE, id));
    if (end2 != end) applyM2(EdgeSegment(end2, end, seg.flags() & ES_REVERSE), points, out, id);
  }

  void applyM1(const EdgeSegment& seg,
               const EdgeSegmentVector& units,
               const PointVector& points,
               EdgeSegmentVector& out,
               int id) const {
    size_t beg = seg.begin(), end = seg.end(), segment_size = end - beg;
    if (segment_size < 2) {
      if (segment_size != 0 && units[beg].size() >= static_cast<size_t>(min_len_)) {
        out.push_back(units[beg]);
        out.back().id(id);
      }
      return;
    }

    size_t unit_size = units[beg].size(), pos = beg + 1;

    const PT* pbeg{};
    const PT* pend{};

    Line<FT> line;
    // try to get initial fit
    for (; beg < end; ++beg) {
      while (unit_size < static_cast<size_t>(min_len_) && pos != end) {
        unit_size += units[pos].size();
        ++pos;
      }

      // segment of all units is still to small
      if (unit_size < static_cast<size_t>(min_len_)) return;

      pbeg = points.data() + units[beg].begin();
      pend = points.data() + units[pos - 1].end();

      // if only one pattern is included, a fit is found
      if (beg + 1 == pos) {
        line = Line<FT>(*pbeg, *(pend - 1));
        break;
      }

      FIT::fit(pbeg, pend, line);

      // check if all distances are less threshold
      FT max_dist = distanceCheck(line, points[units[beg].begin()]);
      for (size_t ubeg = beg; ubeg != pos; ++ubeg) {
        max_dist = std::max(max_dist, distanceCheck(line, points[units[ubeg].end() - 1]));
      }
      if (max_dist <= dist_) break;

      unit_size -= units[beg].size();
    }

    // add units
    for (; pos < end; ++pos) {
      if (distanceCheck(line, points[units[pos].end() - 1]) > dist_) break;
    }

    out.push_back(EdgeSegment(units[beg].begin(), units[pos - 1].end(), units[beg].flags() & ES_REVERSE, id));
    if (pos != end) applyM1(EdgeSegment(pos, end), units, points, out, id);
  }

  void applyM2(const EdgeSegment& seg,
               const EdgeSegmentVector& units,
               const PointVector& points,
               EdgeSegmentVector& out,
               int id) const {
    size_t beg = seg.begin(), end = seg.end(), segment_size = end - beg;
    if (segment_size < 2) {
      if (segment_size != 0 && units[beg].size() >= static_cast<size_t>(min_len_)) {
        out.push_back(units[beg]);
        out.back().id(id);
      }
      return;
    }

    size_t unit_size = units[beg].size(), pos = beg + 1;

    const PT* pbeg = nullptr;
    const PT* pend = nullptr;

    Vec2<FT> normal = Vec2<FT>::Zero();
    Vec2<FT> centroid = Vec2<FT>::Zero();
    FT max_dist = 0;
    FT dist_norm = 0;
    // try to get initial fit
    for (; beg < end; ++beg) {
      while (unit_size < static_cast<size_t>(min_len_) && pos != end) {
        unit_size += units[pos].size();
        ++pos;
      }

      // segment of all units is still to small
      if (unit_size < static_cast<size_t>(min_len_)) return;

      pbeg = points.data() + units[beg].begin();
      pend = points.data() + units[pos - 1].end();

      // if only one pattern is included, a fit is found
      if (beg + 1 == pos) {
        normal[0] = static_cast<FT>(getY(*pbeg) - getY(*(pend - 1)));
        normal[1] = static_cast<FT>(getX(*(pend - 1)) - getX(*pbeg));
        centroid[0] = static_cast<FT>(getX(*pbeg));
        centroid[1] = static_cast<FT>(getY(*pbeg));
        dist_norm = dist_ * l2_norm<FT>(normal);
        break;
      }

      FIT::fit_unorm(pbeg, pend, getX(centroid), getY(centroid), getX(normal), getY(normal));
      dist_norm = dist_ * l2_norm<FT>(normal);

      // check if all distances are less threshold
      max_dist = distanceCheck(normal, centroid, points[units[beg].begin()]);
      for (size_t ubeg = beg; ubeg != pos; ++ubeg) {
        max_dist = std::max(max_dist, distanceCheck(normal, centroid, points[units[ubeg].end() - 1]));
      }
      if (max_dist <= dist_norm) break;

      unit_size -= units[beg].size();
    }

    // add unit
    for (; pos < end; ++pos) {
      if (distanceCheck(normal, centroid, points[units[pos].end() - 1]) > dist_norm) break;
    }

    out.push_back(EdgeSegment(units[beg].begin(), units[pos - 1].end(), units[beg].flags() & ES_REVERSE, id));
    if (pos != end) applyM2(EdgeSegment(pos, end), units, points, out, id);
  }
};

/// @brief Line segment splitter that fits the line again after every added point.
///
/// A window of minLength() points slides along a segment until all of them lie within distance() of their fitted line.
/// A following point is added if it lies within distance() of the line, the line is fitted again, and the run ends
/// when any of its points then lies further away. The rest of the segment is processed in the same way.
///
/// @tparam FT Floating-point type of the distance calculations
/// @tparam PT Point type
/// @tparam FIT Line fit with fit()
template <class FT, class PT = Vec2i, class FIT = EigenFit<FT, PT>>
class AdaptiveLeastSquareSplit : public ValueManager {
  FT dist_;
  int min_len_, mode_;

  void init() {
    this->add("split_error_distance",
              std::bind(&AdaptiveLeastSquareSplit<FT, PT, FIT>::valueDistance, this, std::placeholders::_1),
              "Error distance.");
    this->add("split_min_length",
              std::bind(&AdaptiveLeastSquareSplit<FT, PT, FIT>::valueMinLength, this, std::placeholders::_1),
              "Minimal length (number of pixels).");
  }

 public:
  /// @brief Floating-point type of the distance calculations.
  typedef FT float_type;
  /// @brief Point type.
  typedef PT point_type;
  /// @brief Vector of points.
  typedef std::vector<PT> PointVector;

  /// @brief Construct a splitter.
  ///
  /// @param dist Largest distance in pixels a point may have from the fitted line, 0 or more
  /// @param minp Number of points of the window a line is first fitted to, which is also the minimum segment length
  /// @throws cv::Exception If @p dist is negative or not a number.
  AdaptiveLeastSquareSplit(FT dist = 1, int minp = 15)
      : dist_(checkAtLeast("split_error_distance", dist, FT(0))), min_len_(minp), mode_(0) {
    init();
  }

  /// @brief Construct from option name-value pairs.
  ///
  /// @param options Values for "split_error_distance" and "split_min_length"; the others keep their defaults
  AdaptiveLeastSquareSplit(const ValueManager::NameValueVector& options) : dist_(1), min_len_(15), mode_(0) {
    init();
    this->value(options);
  }

  /// @brief Construct from an option initializer list.
  ///
  /// @param options Values for "split_error_distance" and "split_min_length"; the others keep their defaults
  AdaptiveLeastSquareSplit(ValueManager::InitializerList options) : dist_(1), min_len_(15), mode_(0) {
    init();
    this->value(options);
  }

  /// @brief Get or set the error distance as a Value, the accessor behind the option "split_error_distance".
  ///
  /// @param d New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueDistance(const Value& d = Value::NAV()) {
    if (d.type()) distance(d.get<FT>());
    return dist_;
  }

  /// @brief Get the maximum distance of a point to its line.
  /// @return Distance in pixels
  FT distance() const { return dist_; }

  /// @brief Set the maximum distance of a point to its line.
  /// @param d Distance in pixels, 0 or more
  /// @throws cv::Exception If the value is negative or not a number.
  void distance(FT d) { dist_ = checkAtLeast("split_error_distance", d, FT(0)); }

  /// @brief Get or set the minimum length as a Value, the accessor behind the option "split_min_length".
  ///
  /// @param p New value, or Value::NAV() to only read
  /// @return The value after the call
  Value valueMinLength(const Value& p = Value::NAV()) {
    if (p.type()) minLength(p.getInt());
    return min_len_;
  }

  /// @brief Get the minimum segment length.
  ///
  /// @return Number of points
  int minLength() const { return min_len_; }

  /// @brief Set the minimum segment length.
  ///
  /// The value is not checked.
  ///
  /// @param p Number of points
  void minLength(int p) { min_len_ = p; }

  /// @brief Do nothing; this splitter needs no image data.
  ///
  /// The method exists so that all splitters can be set up the same way.
  ///
  /// @tparam GRAD Gradient type
  /// @tparam NMS Non-maximum suppression type
  /// @param grad Gradient result, ignored
  /// @param nms Non-maximum suppression result, ignored
  template <class GRAD, class NMS>
  void setup(const GRAD& grad, const NMS& nms) {
    static_cast<void>(grad);
    static_cast<void>(nms);
  }

  /// @brief Do nothing; this splitter needs no image data.
  void setup(const EdgeSourceI&) {}

  /// @brief Split edge segments into runs that stay close to a fitted line.
  ///
  /// An output segment has the index of its input segment in @p in as id. Points that fit no run are left out, so the
  /// output may not cover the input.
  ///
  /// @param in Segments to split, ranges into @p points
  /// @param points Edge points the segments refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in, const PointVector& points, EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(in.size() * 3);
    int id = 0;
    for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyD(seg, points, out, id++); });
  }

  /// @brief Split a single edge segment.
  ///
  /// @param in Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& in, const PointVector& points, EdgeSegmentVector& out, int id = 0) const {
    out.clear();
    applyD(in, points, out, id);
  }

  /// @brief Split the segments of an edge segment detector.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its segments() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void apply(const EsdBase<DT, PT>& in, EdgeSegmentVector& out) const {
    apply(in.segments(), in.points(), out);
  }

  /// @brief Split the segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; only its segments() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void apply(const EsdBase<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.segments(), points, out);
  }

  /// @brief Split a segment and append the pieces.
  ///
  /// @param seg Segment to split, a range into @p points
  /// @param points Edge points the segment refers to
  /// @param out Output segments, appended to
  /// @param id Id for the output segments
  inline void applyD(const EdgeSegment& seg, const PointVector& points, EdgeSegmentVector& out, int id) const {
    const PT* pPoints = points.data();
    const PT* pbeg;
    const PT* pend;
    size_t beg = seg.begin(), end = seg.end();
    if (end - beg < static_cast<size_t>(min_len_)) return;
    // the last point where a window of min_len_ points can start
    const size_t last = end - static_cast<size_t>(min_len_);

    Line<FT> line;
    for (; beg <= last; ++beg) {
      pbeg = pPoints + beg;
      pend = pbeg + min_len_;

      FIT::fit(pbeg, pend, line);
      if (allWithin(pbeg, pend, dist_, [&](const PT& p) { return distanceCheck(line, p); })) break;
    }

    // nothing found
    if (beg > last) return;

    size_t end2 = beg + static_cast<size_t>(min_len_);
    pbeg = pPoints + beg;
    pend = pPoints + end2;

    // add points
    for (; end2 < end; ++end2) {
      if (distanceCheck(line, *pend) > dist_) break;

      ++pend;
      // update line fit
      FIT::fit(pbeg, pend, line);

      // test if all points still fit
      if (!allWithin(pbeg, pend, dist_, [&](const PT& p) { return distanceCheck(line, p); })) break;
    }

    out.push_back(EdgeSegment(beg, end2, seg.flags() & ES_REVERSE, id));
    if (end2 != end) applyD(EdgeSegment(end2, end, seg.flags() & ES_REVERSE), points, out, id);
  }

  /// @brief Split segments that consist of units, only at unit boundaries.
  ///
  /// The output segments of the n-th input segment have id n, counted from 0.
  ///
  /// @param in Segments to split, ranges into @p units
  /// @param units Parts of the segments, for example patterns, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  inline void apply(const EdgeSegmentVector& in,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out) const {
    out.clear();
    out.reserve(units.size());
    int id = 0;
    for_each(in.begin(), in.end(), [&](const EdgeSegment& seg) { applyD(seg, units, points, out, id++); });
  }

  /// @brief Split a single segment that consists of units.
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points; cleared first
  /// @param id Id for the output segments
  inline void apply(const EdgeSegment& seg,
                    const EdgeSegmentVector& units,
                    const PointVector& points,
                    EdgeSegmentVector& out,
                    int id = 0) const {
    out.clear();
    applyD(seg, units, points, out, id);
  }

  /// @brief Split the pattern segments of a pattern detector, only at pattern boundaries.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @param in Detector that has already run; its patternSegments(), patterns() and points() are read
  /// @param out Output segments, ranges into in.points(); cleared first
  template <class DT>
  inline void applyP(const EsdBasePattern<DT, PT>& in, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), in.points(), out);
  }

  /// @brief Split the pattern segments of a detector whose point type differs from the splitter's.
  ///
  /// @tparam DT Magnitude type of the detector
  /// @tparam NPT Point type of the detector
  /// @param in Detector that has already run; its patternSegments() and patterns() are read
  /// @param points Coordinates of the detector's points, in the same order as in.points()
  /// @param out Output segments, ranges into @p points; cleared first
  template <class DT, class NPT>
  inline void applyP(const EsdBasePattern<DT, NPT>& in, const PointVector& points, EdgeSegmentVector& out) const {
    apply(in.patternSegments(), in.patterns(), points, out);
  }

  /// @brief Split a segment of units and append the pieces.
  ///
  /// Units are collected until they hold minLength() points and are accepted if the first point and the unit end points
  /// lie within distance() of the fitted line; a single unit is taken as it is. The line is fitted again with every
  /// further unit, and the run ends before the unit that no longer fits.
  ///
  /// @param seg Segment to split, a range into @p units
  /// @param units Parts of the segment, each a range into @p points
  /// @param points Edge points the units refer to
  /// @param out Output segments, ranges into @p points, appended to
  /// @param id Id for the output segments
  inline void applyD(const EdgeSegment& seg,
                     const EdgeSegmentVector& units,
                     const PointVector& points,
                     EdgeSegmentVector& out,
                     int id) const {
    size_t beg = seg.begin(), end = seg.end(), segment_size = end - beg;
    if (segment_size < 2) {
      if (segment_size != 0 && units[beg].size() >= static_cast<size_t>(min_len_)) {
        out.push_back(units[beg]);
        out.back().id(id);
      }
      return;
    }

    size_t unit_size = units[beg].size(), pos = beg + 1;

    const PT* pbeg{};
    const PT* pend{};

    Line<FT> line;
    // try to get initial fit
    for (; beg < end; ++beg) {
      while (unit_size < static_cast<size_t>(min_len_) && pos != end) {
        unit_size += units[pos].size();
        ++pos;
      }

      // segment of all units is still to small
      if (unit_size < static_cast<size_t>(min_len_)) return;

      pbeg = points.data() + units[beg].begin();
      pend = points.data() + units[pos - 1].end();

      // if only one pattern is included, a fit is found
      if (beg + 1 == pos) {
        line = Line<FT>(*pbeg, *(pend - 1));
        break;
      }

      FIT::fit(pbeg, pend, line);

      // check if all distances are less threshold
      FT max_dist = distanceCheck(line, points[units[beg].begin()]);
      for (size_t ubeg = beg; ubeg != pos; ++ubeg) {
        max_dist = std::max(max_dist, distanceCheck(line, points[units[ubeg].end() - 1]));
      }
      if (max_dist <= dist_) break;

      unit_size -= units[beg].size();
    }

    // add unit
    for (; pos < end; ++pos) {
      if (distanceCheck(line, points[units[pos].end() - 1]) > dist_) break;
      pend = points.data() + units[pos].end();

      // update line fit
      FIT::fit(pbeg, pend, line);

      // test if all points still fit
      FT max_dist = distanceCheck(line, points[units[beg].begin()]);
      for (size_t ubeg = beg; ubeg <= pos; ++ubeg) {
        max_dist = std::max(max_dist, distanceCheck(line, points[units[ubeg].end() - 1]));
      }
      if (max_dist > dist_) break;
    }

    out.push_back(EdgeSegment(units[beg].begin(), units[pos - 1].end(), units[beg].flags() & ES_REVERSE, id));
    if (pos != end) applyD(EdgeSegment(pos, end), units, points, out, id);
  }
};

}  // namespace lsfm
