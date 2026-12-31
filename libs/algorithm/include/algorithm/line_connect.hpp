//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_connect.hpp
/// @brief Connect segments of one line across a gap, using gradient magnitude.

#pragma once

#include <geometry/line.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <utility/value_manager.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace lsfm {

/// @brief Connects segments of one line using gradient magnitude evidence.
///
/// Two segments are connected if they lie on one line, their nearest endpoints
/// are close, and the gradient response between these endpoints is strong enough.
/// They lie on one line if all four endpoints are within `max_distance` of the
/// straight line between the two that are farthest apart. That segment replaces
/// them, running the way of the longer one.
///
/// @tparam FT Floating-point type (float or double).
template <class FT>
class LineConnect : public ValueManager {
 public:
  /// @brief Line segment type connected by this class.
  using LineSegmentType = LineSegment<FT>;
  /// @brief List of line segments.
  using LineSegmentVector = std::vector<LineSegmentType>;

  /// @brief Construct with default parameters.
  LineConnect() : ValueManager(), max_radius_(15), accuracy_(2), threshold_(10), max_angle_(0), max_distance_(1) {
    init();
  }

  /// @brief Construct with explicit parameters.
  /// @param max_radius Maximum distance between endpoints to consider connection.
  /// @param accuracy Sampling step along the connecting path.
  /// @param threshold Minimum average gradient magnitude along the connection.
  /// @param max_angle Maximum angle difference in degrees between two segments
  ///        to consider connection. 0 disables the check (default).
  /// @param max_distance Largest distance of an endpoint from the joined line.
  LineConnect(FT max_radius, FT accuracy, FT threshold, FT max_angle = 0, FT max_distance = 1)
      : ValueManager(),
        max_radius_(max_radius),
        accuracy_(accuracy),
        threshold_(threshold),
        max_angle_(max_angle),
        max_distance_(max_distance) {
    init();
  }

  /// @brief Construct from initializer list of named parameters.
  /// @param il Initializer list of NameValuePair entries.
  explicit LineConnect(InitializerList il) : LineConnect() { value(il); }

  /// @brief Construct from vector of named parameters.
  /// @param nv Vector of NameValuePair entries.
  explicit LineConnect(const NameValueVector& nv) : LineConnect() { value(nv); }

  virtual ~LineConnect() = default;

  /// @brief Connect line segments using the provided magnitude map.
  /// @param input Input line segments.
  /// @param output Output connected line segments.
  /// @param magnitude Gradient magnitude image (CV_32F or CV_64F).
  void connect_lines(const LineSegmentVector& input, LineSegmentVector& output, const cv::Mat& magnitude) const {
    output.clear();
    if (input.empty()) return;

    std::vector<bool> used(input.size(), false);
    LineSegmentVector working(input);

    bool connected_any = true;
    while (connected_any) {
      connected_any = false;
      for (std::size_t i = 0; i < working.size(); ++i) {
        if (used[i]) continue;

        FT best_score = static_cast<FT>(0);
        std::size_t best_j = 0;
        LineSegmentType best_joined;

        for (std::size_t j = i + 1; j < working.size(); ++j) {
          if (used[j]) continue;

          LineSegmentType joined;
          const FT score = evaluate_connection(working[i], working[j], magnitude, joined);
          if (score > best_score) {
            best_score = score;
            best_j = j;
            best_joined = joined;
          }
        }

        if (best_score > threshold_) {
          working[i] = best_joined;
          used[best_j] = true;
          connected_any = true;
        }
      }

      if (connected_any) {
        LineSegmentVector next;
        next.reserve(working.size());
        for (std::size_t i = 0; i < working.size(); ++i) {
          if (!used[i]) {
            next.push_back(working[i]);
          }
        }
        working = std::move(next);
        used.assign(working.size(), false);
      }
    }
    output = std::move(working);
  }

  /// @brief Connect line segments, computing magnitude from source image.
  /// @param input Input line segments.
  /// @param output Output connected line segments.
  /// @param src Source grayscale image.
  /// @param magnitude Gradient magnitude image. Used as it is if not empty; else it is computed from @p src with
  ///        Sobel gradients and returned as CV_64F.
  void connect_lines(const LineSegmentVector& input,
                     LineSegmentVector& output,
                     const cv::Mat& src,
                     cv::Mat& magnitude) const {
    if (magnitude.empty()) {
      cv::Mat grad_x, grad_y;
      cv::Sobel(src, grad_x, CV_64F, 1, 0);
      cv::Sobel(src, grad_y, CV_64F, 0, 1);
      cv::magnitude(grad_x, grad_y, magnitude);
    }
    connect_lines(input, output, magnitude);
  }

 private:
  FT max_radius_;    ///< @brief Maximum endpoint distance for connection candidates.
  FT accuracy_;      ///< @brief Sampling step along the connecting path.
  FT threshold_;     ///< @brief Minimum average gradient magnitude for connection.
  FT max_angle_;     ///< @brief Maximum angle difference in degrees (0 = disabled).
  FT max_distance_;  ///< @brief Maximum distance of an endpoint from the joined line.

  /// @brief Register parameters with ValueManager.
  void init() {
    this->template addOwned<LineConnect>(
        "max_radius",
        [](LineConnect& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.max_radius_ = static_cast<FT>(static_cast<double>(v));
          return Value(static_cast<double>(obj.max_radius_));
        },
        "Maximum endpoint distance for connection candidates");
    this->template addOwned<LineConnect>(
        "accuracy",
        [](LineConnect& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.accuracy_ = static_cast<FT>(static_cast<double>(v));
          return Value(static_cast<double>(obj.accuracy_));
        },
        "Sampling step along the connecting path");
    this->template addOwned<LineConnect>(
        "threshold",
        [](LineConnect& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.threshold_ = static_cast<FT>(static_cast<double>(v));
          return Value(static_cast<double>(obj.threshold_));
        },
        "Minimum average gradient magnitude for connection");
    this->template addOwned<LineConnect>(
        "max_angle",
        [](LineConnect& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.max_angle_ = static_cast<FT>(static_cast<double>(v));
          return Value(static_cast<double>(obj.max_angle_));
        },
        "Maximum angle difference in degrees (0 = disabled)");
    this->template addOwned<LineConnect>(
        "max_distance",
        [](LineConnect& obj, const Value& v) -> Value {
          if (v.type() != Value::NOT_A_VALUE) obj.max_distance_ = static_cast<FT>(static_cast<double>(v));
          return Value(static_cast<double>(obj.max_distance_));
        },
        "Maximum distance of an endpoint from the joined line");
  }

  /// @brief Evaluate a potential connection of two segments.
  /// @param a First segment.
  /// @param b Second segment.
  /// @param magnitude Gradient magnitude image.
  /// @param[out] joined The segment that replaces both, set if the score is above 0.
  /// @return Average gradient magnitude between the nearest endpoints, or 0 if the
  ///         two do not lie on one line or are too far apart.
  FT evaluate_connection(const LineSegmentType& a,
                         const LineSegmentType& b,
                         const cv::Mat& magnitude,
                         LineSegmentType& joined) const {
    using point_type = typename LineSegmentType::point_type;

    // Angle check: reject pairs whose directions differ too much.
    // Direction is undirected (normalized to 0..PI/2).
    if (max_angle_ > static_cast<FT>(0)) {
      FT angle_a = std::atan2(getY(a.endPoint()) - getY(a.startPoint()), getX(a.endPoint()) - getX(a.startPoint()));
      FT angle_b = std::atan2(getY(b.endPoint()) - getY(b.startPoint()), getX(b.endPoint()) - getX(b.startPoint()));
      FT angle_diff = std::abs(angle_a - angle_b);
      if (angle_diff > static_cast<FT>(CV_PI)) {
        angle_diff = static_cast<FT>(2 * CV_PI) - angle_diff;
      }
      // Normalize to 0..PI/2 (undirected segments)
      if (angle_diff > static_cast<FT>(CV_PI / 2)) {
        angle_diff = static_cast<FT>(CV_PI) - angle_diff;
      }
      FT angle_deg = angle_diff * static_cast<FT>(180.0 / CV_PI);
      if (angle_deg > max_angle_) return static_cast<FT>(0);
    }

    // The path to test runs between the nearest endpoints of the two.
    const std::array<point_type, 2> ends_a = {a.startPoint(), a.endPoint()};
    const std::array<point_type, 2> ends_b = {b.startPoint(), b.endPoint()};
    point_type from = ends_a[0], to = ends_b[0];
    FT gap = distance(from, to);
    for (const auto& p : ends_a) {
      for (const auto& q : ends_b) {
        const FT d = distance(p, q);
        if (d < gap) {
          gap = d;
          from = p;
          to = q;
        }
      }
    }
    if (gap > max_radius_) return static_cast<FT>(0);

    // The joined segment runs between the two endpoints that are farthest apart.
    const std::array<point_type, 4> ends = {ends_a[0], ends_a[1], ends_b[0], ends_b[1]};
    std::size_t first = 0, last = 1;
    FT length = 0;
    for (std::size_t i = 0; i < ends.size(); ++i) {
      for (std::size_t j = i + 1; j < ends.size(); ++j) {
        const FT d = distance(ends[i], ends[j]);
        if (d > length) {
          length = d;
          first = i;
          last = j;
        }
      }
    }
    if (length <= 0) return static_cast<FT>(0);

    // Both lie on one line if every endpoint is close to it.
    const FT dx = (getX(ends[last]) - getX(ends[first])) / length;
    const FT dy = (getY(ends[last]) - getY(ends[first])) / length;
    for (const auto& p : ends) {
      const FT off = std::abs((getX(p) - getX(ends[first])) * dy - (getY(p) - getY(ends[first])) * dx);
      if (off > max_distance_) return static_cast<FT>(0);
    }

    // Run the way of the longer segment, whose direction is the better known one.
    const LineSegmentType& longer = distance(ends_a[0], ends_a[1]) < distance(ends_b[0], ends_b[1]) ? b : a;
    const bool against = (getX(longer.endPoint()) - getX(longer.startPoint())) * dx +
                             (getY(longer.endPoint()) - getY(longer.startPoint())) * dy <
                         0;
    joined = against ? LineSegmentType(ends[last], ends[first]) : LineSegmentType(ends[first], ends[last]);

    return sample_path(from, to, magnitude, gap);
  }

  /// @brief Distance between two points.
  /// @param p First point.
  /// @param q Second point.
  /// @return Euclidean distance.
  static FT distance(const typename LineSegmentType::point_type& p, const typename LineSegmentType::point_type& q) {
    // not std::hypot, which is slow and here needs no guard against overflow
    const FT dx = getX(q) - getX(p), dy = getY(q) - getY(p);
    return std::sqrt(dx * dx + dy * dy);
  }

  /// @brief Sample gradient magnitude along a straight path between two points.
  /// @param from Start point.
  /// @param to End point.
  /// @param magnitude Gradient magnitude image.
  /// @param dist Pre-computed distance between from and to.
  /// @return Average gradient magnitude along the path.
  FT sample_path(const typename LineSegmentType::point_type& from,
                 const typename LineSegmentType::point_type& to,
                 const cv::Mat& magnitude,
                 FT dist) const {
    FT step = std::max(accuracy_, static_cast<FT>(0.5));
    int n_samples = std::max(2, static_cast<int>(dist / step));
    FT sum = 0;
    int valid = 0;

    for (int s = 0; s <= n_samples; ++s) {
      FT t = static_cast<FT>(s) / static_cast<FT>(n_samples);
      FT x = getX(from) + t * (getX(to) - getX(from));
      FT y = getY(from) + t * (getY(to) - getY(from));

      int ix = static_cast<int>(std::round(static_cast<double>(x)));
      int iy = static_cast<int>(std::round(static_cast<double>(y)));

      if (ix >= 0 && ix < magnitude.cols && iy >= 0 && iy < magnitude.rows) {
        switch (magnitude.depth()) {
          case CV_8U:
            sum += static_cast<FT>(magnitude.at<uchar>(iy, ix));
            break;
          case CV_16U:
            sum += static_cast<FT>(magnitude.at<ushort>(iy, ix));
            break;
          case CV_16S:
            sum += static_cast<FT>(magnitude.at<short>(iy, ix));
            break;
          case CV_32S:
            sum += static_cast<FT>(magnitude.at<int>(iy, ix));
            break;
          case CV_32F:
            sum += static_cast<FT>(magnitude.at<float>(iy, ix));
            break;
          case CV_64F:
          default:
            sum += static_cast<FT>(magnitude.at<double>(iy, ix));
            break;
        }
        ++valid;
      }
    }
    return valid > 0 ? sum / static_cast<FT>(valid) : static_cast<FT>(0);
  }
};

}  // namespace lsfm
