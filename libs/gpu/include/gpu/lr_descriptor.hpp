//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lr_descriptor.hpp
/// @brief The left-right gradient and image descriptor of line segments, computed on the CPU or on a CUDA device, as
/// the backend policy decides per call.

#pragma once

#include <geometry/line.hpp>
#include <gpu/backend.hpp>
#include <opencv2/core/core.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Where a left-right descriptor samples, as `FdcGenericLR` of `lib_lfd` takes it.
///
/// Each side of a line has two rows, two pixels apart. The right side's rows are those of the left side with `pos` and
/// `step_dir` negated.
struct LrSpec {
  float pos = -1.0F;      ///< @brief The offset of the left side's first row from the line, along its normal
  float step_dir = 1.0F;  ///< @brief The direction from the left side's first row to its second, 1 along the normal
  float lstep = 1.0F;     ///< @brief The distance of two samples along the line in pixels, more than 0
};

/// @brief The operation name a switched left-right descriptor asks the policy about.
/// @return `lr.grad_img`.
[[nodiscard]] std::string lr_operation();

/// @brief The number of positions the descriptor of a line samples, its share of the size the policy is asked with.
/// @param line The line segment, shorter than 2^31 pixels.
/// @param spec Where it samples; its `lstep` gives a row fewer than 2^31 positions.
/// @return The line's length in whole pixels, at least one, divided by `lstep` and cut to a whole number, times the
/// four rows.
[[nodiscard]] std::uint64_t lr_sampled_positions(const LineSegment2f& line, const LrSpec& spec);

/// @brief The left-right descriptors of line segments, computed where the backend policy says.
///
/// The descriptors are those of `FdcGenericLR<float, LineSegment<float>, GchGradImgInterpolate<float>>` of `lib_lfd`,
/// which the stereo and motion line matchers use: per side and row the means and deviations of the gradient's parts
/// along and across the line and of the image. One descriptor of `kValues` values is one row of a `CV_32FC1` matrix.
/// The policy is asked with the number of sampled positions as its size, `lr_sampled_positions` over the lines. A call
/// that samples no position runs on the CPU in every mode, and so does every call of a build without CUDA.
///
/// A device sums the rows and the host makes the descriptors from the sums. They equal the CPU's to the last bit where
/// the CPU code fuses no multiplication and addition, as a build for baseline x86-64 does not. Where the device fails,
/// the call runs on the CPU and the reason says so.
class SwitchedLrDescriptor {
 public:
  static constexpr int kValues = 40;  ///< @brief The values of a descriptor: two sides, two rows, ten values

  /// @brief Create a descriptor that decides per call with the policy and this machine's context.
  /// @param spec Where it samples.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a value of `spec` is not finite or `lstep` is not above 0.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedLrDescriptor(const LrSpec& spec = LrSpec(), const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a descriptor that decides with a given context, which tests and the calibration use.
  /// @param spec Where it samples.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the descriptor.
  /// @throws std::invalid_argument When a value of `spec` is not finite or `lstep` is not above 0.
  SwitchedLrDescriptor(const LrSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the descriptor and the state it holds.
  ~SwitchedLrDescriptor();

  /// @brief A descriptor holds the state of its last call and is not copyable.
  SwitchedLrDescriptor(const SwitchedLrDescriptor&) = delete;

  /// @brief A descriptor holds the state of its last call and is not assignable.
  /// @return The descriptor assigned to; the function is deleted.
  SwitchedLrDescriptor& operator=(const SwitchedLrDescriptor&) = delete;

  /// @brief Compute the descriptor of every line.
  ///
  /// The images are read at the nearest pixel, and a position outside them reads the nearest pixel inside.
  /// @param gx The gradient in x, `CV_16SC1` or `CV_32FC1`; without a line it may be empty.
  /// @param gy The gradient in y, with the type and size of `gx`.
  /// @param img The image, of the same size: `CV_8UC1` with `CV_16SC1` gradients, `CV_32FC1` with `CV_32FC1` ones.
  /// @param lines The line segments.
  /// @return The descriptors, `descriptors()`: one row per line in their order, and no row without a line. The row of a
  /// line whose length in whole pixels is below `lstep` is not a number, as `FdcGenericLR` gives it; a line shorter
  /// than a pixel counts as one pixel long.
  /// @throws std::invalid_argument When the images are not 2-D matrices of one size and of the types above, are empty
  /// while there is a line (three empty images of any type are accepted without one), when a line is not finite, when
  /// `lstep` gives a row of it more than 2^24 positions, or when its rows reach beyond 2^24 pixels from the origin: the
  /// center's coordinate plus half the length plus the farther row's offset, in x or in y, both stretched by a normal
  /// longer than one.
  const cv::Mat& describe(const cv::Mat& gx,
                          const cv::Mat& gy,
                          const cv::Mat& img,
                          const std::vector<LineSegment2f>& lines);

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

  /// @brief Where the descriptor samples.
  /// @return The spec it was created with.
  [[nodiscard]] const LrSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
