//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lbd.hpp
/// @brief The LBD descriptor of line segments, computed on the backend the policy decides per call.

#pragma once

#include <geometry/line.hpp>
#include <gpu/backend.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lsfm {

/// @brief The support region of an LBD descriptor, as `FdcLBD` of `lib_lfd` takes it.
struct LbdSpec {
  int bands = 9;       ///< @brief The number of bands along the line, 1 to 100
  int band_width = 7;  ///< @brief The number of pixel rows of one band, 1 to 100
};

/// @brief The operation name a switched LBD descriptor asks the policy about.
/// @param spec The bands and their width.
/// @return `lbd.<bands>x<band width>`, such as `lbd.9x7`.
[[nodiscard]] std::string lbd_operation(const LbdSpec& spec);

/// @brief The number of pixels the descriptor of a line samples, its share of the size the policy is asked with.
/// @param line The line segment, shorter than 2^31 pixels.
/// @param spec The bands and their width.
/// @return The line's length in whole pixels times `bands` times `band_width`.
[[nodiscard]] std::uint64_t lbd_sampled_pixels(const LineSegment2f& line, const LbdSpec& spec);

/// @brief The LBD descriptors of line segments, computed where the backend policy says.
///
/// The descriptors are those of `FdcLBD<float, LineSegment<float>, MT>` of `lib_lfd`, `MT` being the type of the
/// gradients, with one descriptor of `bands` times 8 values per row of a `CV_32FC1` matrix, the layout
/// `SwitchedMatcher` takes. The policy is asked with the number of pixels the descriptors sample as its size: over
/// the lines, the length in whole pixels times `bands` times `band_width`. A call that samples no pixel runs on the
/// CPU in every mode, and so does every call of a build without CUDA.
///
/// A device sums the gradient over the bands and the host makes the descriptors from the sums. They equal the CPU's to
/// the last bit where the CPU code fuses no multiplication and addition, as a build for baseline x86-64 does not. Where
/// the device fails, the call runs on the CPU and the reason says so.
class SwitchedLbd {
 public:
  /// @brief Create a descriptor that decides per call with the policy and this machine's context.
  /// @param spec The bands and their width.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When `bands` or `band_width` is outside 1 to 100.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedLbd(const LbdSpec& spec = LbdSpec(), const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a descriptor that decides with a given context, which tests and the calibration use.
  /// @param spec The bands and their width.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the descriptor.
  /// @throws std::invalid_argument When `bands` or `band_width` is outside 1 to 100.
  SwitchedLbd(const LbdSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the descriptor and the state it holds.
  ~SwitchedLbd();

  /// @brief A descriptor holds the state of its last call and is not copyable.
  SwitchedLbd(const SwitchedLbd&) = delete;

  /// @brief A descriptor holds the state of its last call and is not assignable.
  /// @return The descriptor assigned to; the function is deleted.
  SwitchedLbd& operator=(const SwitchedLbd&) = delete;

  /// @brief Compute the descriptor of every line.
  ///
  /// The gradient is read at the nearest pixel, and a position outside the image reads the nearest pixel of it. The
  /// region of a line is its length by `bands * band_width` pixels, centered at the segment's center and laid along
  /// its direction.
  /// @param dx The gradient in x, `CV_16SC1` or `CV_32FC1`; without a line it may be empty.
  /// @param dy The gradient in y, with the type and size of `dx`.
  /// @param lines The line segments.
  /// @return The descriptors, `descriptors()`: one row per line in their order, and no row without a line. The row
  /// of a line shorter than a pixel, or over a region without a gradient, is not a number, as `FdcLBD` gives it.
  /// @throws std::invalid_argument When the images are not 2-D matrices of one size, both `CV_16SC1` or both
  /// `CV_32FC1`, are empty while there is a line (two empty images of any type are accepted without one), when a line
  /// is not finite, or when its region reaches beyond 2^24 pixels from the origin: the center's coordinate plus half
  /// the length plus half the region's height, in x or in y, both halves stretched by a normal longer than one.
  const cv::Mat& describe(const cv::Mat& dx, const cv::Mat& dy, const std::vector<LineSegment2f>& lines);

  /// @brief The descriptors of the last `describe`.
  /// @return The matrix, empty before the first call. The next call puts a new one here and leaves the data of a
  /// copy a caller kept unchanged.
  [[nodiscard]] const cv::Mat& descriptors() const;

  /// @brief The backend of the last `describe`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last `describe` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The bands and their width.
  /// @return The spec it was created with.
  [[nodiscard]] const LbdSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
