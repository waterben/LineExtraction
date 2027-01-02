//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_line_chains.hpp
/// @brief The line chains of `line_chains.hpp`, found by kernels on a CUDA device.

#pragma once

#include <gpu/detail/device_frame.hpp>
#include <gpu/detail/line_chains.hpp>
#include <gpu/device_lines.hpp>
#include <gpu/device_view.hpp>
#include <lfd/detail/lbd_bands.hpp>
#include <opencv2/core.hpp>

#include <memory>

namespace lsfm {
namespace detail {

/// @brief How long the stages of one image took, in milliseconds.
struct ChainTimes {
  double edges = 0;     ///< @brief The upload, the gradient and the suppression
  double link = 0;      ///< @brief The linking, up to the ordered points of the kept chains
  double split = 0;     ///< @brief The split into straight ranges
  double fit = 0;       ///< @brief The fit of a line to every range
  double download = 0;  ///< @brief The copy of points, chains and segments to the host
};

/// @brief Finds the segments of `detect_line_chains` on a CUDA device.
///
/// The image is uploaded, everything is computed on the device, and the result comes back in one copy; besides it only
/// single counters are read. Device memory is kept from image to image. An object is used by one thread at a time.
class DeviceLineChains {
 public:
  /// @brief Prepare a device.
  /// @param device The CUDA device index.
  /// @throws std::out_of_range When there is no such device, which is always so in a build without CUDA.
  explicit DeviceLineChains(int device = 0);

  /// @brief Free the device memory.
  ~DeviceLineChains();

  /// @brief The object owns device memory, so it is not copyable.
  DeviceLineChains(const DeviceLineChains&) = delete;

  /// @brief The object is not assignable, for the reason it is not copyable.
  /// @return The object assigned to; the function is deleted.
  DeviceLineChains& operator=(const DeviceLineChains&) = delete;

  /// @brief Find the edges of an image, link them, split the chains and fit the segments, on the device.
  /// @param image A non-empty `CV_8UC1` image with at most 32767 rows and columns, not a region of a larger one.
  /// @param settings The settings.
  /// @param times Receives how long each stage took. The device then finishes a stage before the next one is started,
  /// so all of them together take longer than without. May be null.
  /// @param stream The stream the upload and the work run on.
  /// @return The points, the chains and the segments of `detect_line_chains`.
  /// @throws cv::Exception For what `detect_line_chains` refuses, and for a region of a larger image, whose surrounding
  /// pixels the CPU would read.
  /// @throws std::runtime_error When a CUDA call of the kernels fails.
  /// @throws std::bad_alloc When the device memory does not suffice for the kernels. OpenCV holds the images and the
  /// results on the device and does the copies; it reports both failures as a `cv::Exception`.
  [[nodiscard]] LineChains detect(const cv::Mat& image,
                                  const ChainSettings& settings,
                                  ChainTimes* times = nullptr,
                                  DeviceStream stream = {});

  /// @brief Do the same for an image that is on the device, which is read on the stream and not copied.
  /// @param image A view `check_device_image` accepts for the device of this object.
  /// @param settings The settings.
  /// @param times As in the other overload; there is no upload.
  /// @param stream The stream the work runs on.
  /// @return The points, the chains and the segments of `detect_line_chains`.
  /// @throws std::invalid_argument For a view of another image or device.
  /// @throws std::runtime_error When a CUDA call of the kernels fails.
  /// @throws std::bad_alloc When the device memory does not suffice for the kernels.
  [[nodiscard]] LineChains detect(const DeviceImageView& image,
                                  const ChainSettings& settings,
                                  ChainTimes* times = nullptr,
                                  DeviceStream stream = {});

  /// @brief Do the same for a frame whose upload was started, after waiting for that upload.
  /// @param frame The frame, on the device of this object.
  /// @param settings The settings.
  /// @param times As in the other overload; the upload is what of it was left to wait for.
  /// @param stream The stream the work runs on.
  /// @return The points, the chains and the segments of `detect_line_chains`.
  /// @throws cv::Exception As the other overload does, and for a frame without an image or on another device.
  /// @throws std::runtime_error When a CUDA call of the kernels fails.
  /// @throws std::bad_alloc When the device memory does not suffice for the kernels.
  [[nodiscard]] LineChains detect(DeviceFrame& frame,
                                  const ChainSettings& settings,
                                  ChainTimes* times = nullptr,
                                  DeviceStream stream = {});

  /// @brief Find what `detect` finds and leave it on the device: nothing but single counters is read back. The
  /// result has buffers of its own, so later detections do not change it.
  /// @param image The image, as in `detect`.
  /// @param settings The settings.
  /// @param stream The stream the work runs on, on which the result becomes ready.
  /// @return The handle to the result.
  /// @throws cv::Exception As `detect` does.
  /// @throws std::runtime_error When a CUDA call of the kernels fails.
  /// @throws std::bad_alloc When the device memory does not suffice for the kernels.
  [[nodiscard]] DeviceLines detect_to_device(const cv::Mat& image,
                                             const ChainSettings& settings,
                                             DeviceStream stream = {});

  /// @brief The same for an image that is on the device.
  /// @param image A view `check_device_image` accepts for the device of this object.
  /// @param settings The settings.
  /// @param stream The stream the work runs on.
  /// @return The handle to the result.
  /// @throws std::invalid_argument For a view of another image or device.
  /// @throws std::runtime_error When a CUDA call of the kernels fails.
  /// @throws std::bad_alloc When the device memory does not suffice for the kernels.
  [[nodiscard]] DeviceLines detect_to_device(const DeviceImageView& image,
                                             const ChainSettings& settings,
                                             DeviceStream stream = {});

  /// @brief Copy the gradient the last `detect` computed to host memory, on the stream of that detection.
  /// @return The two derivatives, in matrices of their own; empty ones before the first `detect` and for an image of
  /// fewer than three rows or columns.
  /// @throws cv::Exception When the copy fails.
  [[nodiscard]] ChainGradient gradient();

  /// @brief Compute the LBD descriptors of the segments the last `detect` found, from the segments and the gradient it
  /// left in device memory.
  /// @param bands The bands of the regions.
  /// @return `CV_32FC1` with one row per segment. A row equals what `FdcLBD` gives for the segment's
  /// `LineSegment<float>` and the gradient, where the host's code fuses no multiplication and addition. Without a
  /// segment, and before the first `detect`, it has no row.
  /// @throws std::runtime_error When a CUDA call fails.
  /// @throws std::bad_alloc When the device memory does not suffice.
  [[nodiscard]] cv::Mat describe(const LbdBands<float>& bands);

 private:
  // Find the chains of an image that was checked, whose derivatives `derive` computes, on a stream. With `keep`, the
  // result stays on the device in the handle it points to, and the chains returned are empty.
  template <class Derive>
  LineChains find(cv::Size size,
                  const ChainSettings& settings,
                  ChainTimes* times,
                  DeviceStream stream,
                  Derive derive,
                  DeviceLines* keep = nullptr);

  // The handle to the result the last `find` left in the work buffers.
  DeviceLines make_result(cv::Size size, int points, int chains, int segments, bool has_gradient);

  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
