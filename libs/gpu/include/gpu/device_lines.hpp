//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_lines.hpp
/// @brief The result of a detection that stays on the CUDA device: gradient, edge map, points, chains and segments.
///
/// The header names no CUDA type.

#pragma once

#include <edge/edge_segment.hpp>
#include <geometry/line.hpp>
#include <gpu/device_view.hpp>
#include <opencv2/core.hpp>

#include <memory>
#include <vector>

namespace lsfm {

/// @brief A line segment in device memory: a range of the points and the line fitted to it, which has the normal
/// (`nx`, `ny`) and passes through (`cx`, `cy`).
struct DeviceSegment {
  int begin = 0;   ///< @brief The index of the first point
  int end = 0;     ///< @brief The index behind the last point
  float nx = 0.F;  ///< @brief The x component of the unit normal
  float ny = 0.F;  ///< @brief The y component of the unit normal
  float cx = 0.F;  ///< @brief The x coordinate of the points' centroid
  float cy = 0.F;  ///< @brief The y coordinate of the points' centroid
};

/// @brief A handle to what `LsdChains::detectToDevice` found, which lies in device memory.
///
/// The memory is the handle's. It stays as it is, also while the detector detects further images, until the last copy
/// of the handle is destroyed; the detector then uses it again. So keep the handle until the work that reads its memory
/// is done, or queue that work on the detection's stream. The handle may outlive the detector. Copies are cheap and
/// share the memory, and copies may be used on different threads.
///
/// The results become ready on the stream of the detection. Work on that stream finds them ready; work on another one
/// first calls `waitOn`, and a read on the host calls `wait`. The host accessors wait and copy what they give on the
/// first request, and keep it.
///
/// @code{cpp}
/// const lsfm::DeviceLines lines = detector.detectToDevice(view, stream);
/// lines.waitOn(other);                                    // work queued on `other` now sees the results
/// run_kernel(lines.gx(), lines.deviceSegments(), lines.segmentCount(), other);
/// const auto& segments = lines.lineSegments();            // copied on request
/// @endcode
class DeviceLines {
 public:
  /// @brief What the handle holds; only the library reads it.
  struct State;

  /// @brief A handle to nothing.
  DeviceLines() = default;

  /// @brief A handle to a result, which the detector makes.
  /// @param state The result.
  explicit DeviceLines(std::shared_ptr<const State> state);

  /// @brief Whether the handle holds no result at all. A result without a segment is a result.
  /// @return True for a default handle.
  [[nodiscard]] bool empty() const { return state_ == nullptr; }

  /// @brief The size of the image.
  /// @return The size; zero for an empty handle.
  [[nodiscard]] cv::Size imageSize() const;

  /// @brief The CUDA device the memory belongs to.
  /// @return The device; 0 for an empty handle.
  [[nodiscard]] int device() const;

  /// @brief The stream of the detection.
  /// @return The stream; the default stream for an empty handle.
  [[nodiscard]] DeviceStream stream() const;

  /// @brief Wait on the host until the results are in device memory.
  /// @throws cv::Exception When the wait fails.
  void wait() const;

  /// @brief Make the work queued on a stream after this call wait for the results, without blocking the host.
  /// @param stream A stream of the same device; the default stream when empty.
  /// @throws cv::Exception When the wait cannot be queued.
  void waitOn(DeviceStream stream) const;

  /// @brief The x derivative of the image in device memory, `CV_16S`.
  /// @return The view; empty for an image of fewer than three rows or columns and for an empty handle.
  [[nodiscard]] DeviceImageView gx() const;

  /// @brief The y derivative, as `gx`.
  /// @return The view.
  [[nodiscard]] DeviceImageView gy() const;

  /// @brief The edge map: per pixel, as `CV_8S`, the direction of an edge pixel as `FastNMS8` numbers it, else -1.
  /// @return The view; empty where `gx` is.
  [[nodiscard]] DeviceImageView directionMap() const;

  /// @brief The number of points of all chains.
  /// @return The number.
  [[nodiscard]] int pointCount() const;

  /// @brief The number of chains.
  /// @return The number.
  [[nodiscard]] int chainCount() const;

  /// @brief The number of segments.
  /// @return The number.
  [[nodiscard]] int segmentCount() const;

  /// @brief The pixels of the chains, chain after chain, as one row of `CV_16SC2` with x and y.
  /// @return The view; empty without a point.
  [[nodiscard]] DeviceImageView devicePoints() const;

  /// @brief The range of points of each chain, as one row of `CV_32SC2` with begin and end.
  /// @return The view; empty without a chain.
  [[nodiscard]] DeviceImageView deviceChains() const;

  /// @brief The segments in device memory, `segmentCount` of them.
  /// @return The first segment, a pointer into device memory that only code on the device may read; null without one.
  [[nodiscard]] const DeviceSegment* deviceSegments() const;

  /// @brief The segments as the detector gives them, copied on the first request.
  /// @return One line segment per segment.
  /// @throws cv::Exception When the copy fails.
  [[nodiscard]] const std::vector<LineSegment<float>>& lineSegments() const;

  /// @brief The pixels of the chains, copied on the first request.
  /// @return The points, which `lineSupportSegments` and `segments` index.
  /// @throws cv::Exception When the copy fails.
  [[nodiscard]] const std::vector<Vec2i>& points() const;

  /// @brief The range of `points` each line segment was fitted to, copied on the first request.
  /// @return The ranges, in the order of `lineSegments`.
  /// @throws cv::Exception When the copy fails.
  [[nodiscard]] const EdgeSegmentVector& lineSupportSegments() const;

  /// @brief The chains, copied on the first request.
  /// @return The ranges of `points`.
  /// @throws cv::Exception When the copy fails.
  [[nodiscard]] const EdgeSegmentVector& segments() const;

 private:
  std::shared_ptr<const State> state_{};
};

}  // namespace lsfm
