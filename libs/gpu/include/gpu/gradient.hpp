//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file gradient.hpp
/// @brief An image gradient that runs on the CPU or on a CUDA device, as the backend policy decides per image.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/device_view.hpp>
#include <imgproc/gradient.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace lsfm {

/// @brief The derivative a switched gradient applies.
enum class GradientKind : std::uint8_t {
  kSobel,    ///< @brief The Sobel derivative of `SobelDerivative`
  kScharr,   ///< @brief The Scharr derivative of `ScharrDerivative`, always 3x3
  kGaussian  ///< @brief The Gaussian derivative of `GaussianDerivative`
};

/// @brief The most taps a kernel has to run on the GPU; OpenCV's CUDA separable filters stop at 32.
constexpr int kMaxGpuKernelTaps = 31;

/// @brief The name of a gradient kind, as it appears in an operation name.
/// @param kind The kind.
/// @return `sobel`, `scharr` or `gaussian`.
[[nodiscard]] std::string to_string(GradientKind kind);

/// @brief Read a gradient kind from its name.
/// @param name `sobel`, `scharr` or `gaussian`, in any case.
/// @return The kind.
/// @throws std::invalid_argument When the name is none of them.
[[nodiscard]] GradientKind parse_gradient_kind(const std::string& name);

/// @brief Which derivative a switched gradient applies and how it is set up.
struct GradientSpec {
  GradientKind kind = GradientKind::kSobel;  ///< @brief The derivative
  int kernel_size = 3;   ///< @brief Taps of the kernel; Scharr ignores it, an even value is rounded up
  double range = 3.0;    ///< @brief The Gaussian's range, as `GaussianDerivative` takes it
  double scale = 100.0;  ///< @brief The Gaussian's scale; 1 would round a `short` kernel to zero
};

/// @brief The two separable kernels of a derivative, as its CPU class holds them.
struct GradientKernels {
  cv::Mat derivative{};  ///< @brief The derivative kernel, in the gradient type (`short`) or in `float` if scaled
  cv::Mat smoothing{};   ///< @brief The smoothing kernel, in the type of the derivative kernel
};

/// @brief Build the kernels of a derivative with the CPU classes of `lib_imgproc`.
/// @param spec The derivative.
/// @return Its kernels; `gx` applies the derivative along the rows and the smoothing along the columns, `gy` the
/// reverse.
[[nodiscard]] GradientKernels gradient_kernels(const GradientSpec& spec);

/// @brief The operation name a switched gradient asks the policy about.
/// @param spec The derivative.
/// @return `gradient.<kind>.<taps>`, such as `gradient.sobel.3`, with the taps the kernel really has.
[[nodiscard]] std::string gradient_operation(const GradientSpec& spec);

/// @brief A gradient of 8-bit images that runs where the backend policy says: the CPU class of `lib_imgproc`, or the
/// same separable filter on a CUDA device.
///
/// `gx` and `gy` are `short`, the magnitude is the `float` L2 norm and the direction is `atan2` in radians, as
/// `DerivativeGradient<uchar, short, float, float>` gives them. On the device the image is uploaded, the filters,
/// the magnitude and the direction run there, and each result is downloaded when it is first read. A Gaussian
/// kernel of more than `kMaxGpuKernelTaps` taps, a Sobel kernel of 9 taps or more, whose responses the two backends
/// could round differently, a Gaussian kernel whose response to an 8-bit image can exceed 2^24, or an image no larger
/// than the kernel's reach on a side, runs on the CPU in every mode. A build without CUDA runs on the CPU in every
/// mode.
class SwitchedGradient : public Gradient<uchar, short, float, float> {
 public:
  /// @brief Create a gradient that decides per image with the policy and this machine's context.
  /// @param spec The derivative.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedGradient(const GradientSpec& spec = GradientSpec(), const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a gradient that decides with a given context, which tests and the calibration use.
  /// @param spec The derivative.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the gradient.
  SwitchedGradient(const GradientSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the gradient and the device state it holds.
  ~SwitchedGradient() override;

  /// @brief A gradient holds device state and is not copyable.
  SwitchedGradient(const SwitchedGradient&) = delete;

  /// @brief A gradient holds device state and is not assignable.
  /// @return The gradient assigned to; the function is deleted.
  SwitchedGradient& operator=(const SwitchedGradient&) = delete;

  /// @brief Compute the gradient of an image on the backend the policy chooses for its size.
  /// @param img A single-channel 8-bit image.
  /// @throws std::invalid_argument When the image is not `CV_8UC1` or is empty.
  void process(const cv::Mat& img) override;

  /// @brief The same, with the work on the device on a stream.
  /// @param img A single-channel 8-bit image.
  /// @param stream The stream the upload, the filters and later downloads run on; it must outlive the reading of the
  /// results.
  /// @throws std::invalid_argument As `process` does.
  void process(const cv::Mat& img, DeviceStream stream);

  /// @brief Compute the gradient of an image that is on the policy's device, without copying it to the host.
  ///
  /// The results are those `process` gives for the same pixels. In mode auto the device is taken whatever the size.
  /// Where the policy takes the CPU, or the device fails, the image is copied to the host first.
  /// @param img A view of a `CV_8UC1` image, which is read on the stream.
  /// @param stream The stream the work and later downloads run on; it must outlive the reading of the results.
  /// @throws std::invalid_argument For a view of another image or of memory not on the policy's device.
  /// @throws cv::Exception When the image cannot be copied to the host for the CPU.
  void process(const DeviceImageView& img, DeviceStream stream = {});

  /// @brief The backend of the last `process`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last `process` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The derivative this gradient applies.
  /// @return The spec it was created with.
  [[nodiscard]] const GradientSpec& spec() const;

  /// @brief The operation name of the policy and of the calibration.
  /// @return The name, `gradient_operation(spec())`.
  [[nodiscard]] const std::string& operation() const;

  /// @brief The x derivative of the last image.
  /// @return A `CV_16S` image.
  cv::Mat gx() const override;

  /// @brief The y derivative of the last image.
  /// @return A `CV_16S` image.
  cv::Mat gy() const override;

  /// @brief Both derivatives of the last image.
  /// @param[out] gx The x derivative.
  /// @param[out] gy The y derivative.
  void directionals(cv::Mat& gx, cv::Mat& gy) const override;

  /// @brief The gradient range of a component.
  /// @return The range the CPU gradient reports.
  [[nodiscard]] GradientRange gradientRange() const override;

  /// @brief The L2 magnitude of the last image.
  /// @return A `CV_32F` image.
  cv::Mat magnitude() const override;

  /// @brief The range the magnitude can take.
  /// @return The range the CPU gradient reports.
  [[nodiscard]] MagnitudeRange magnitudeRange() const override;

  /// @brief The norm of the magnitude.
  /// @return `NormType::NORM_L2`.
  [[nodiscard]] NormType normType() const override;

  /// @brief The direction of the last image, `atan2(gy, gx)`.
  /// @return A `CV_32F` image in radians, from -pi to pi.
  cv::Mat direction() const override;

  /// @brief The range of the direction.
  /// @return From -pi to pi.
  [[nodiscard]] DirectionRange directionRange() const override;

  /// @brief The name of the operator.
  /// @return `switched_` and the name of the derivative.
  [[nodiscard]] std::string name() const override;

 private:
  struct Impl;                  ///< @brief The CPU gradient, the device state and the cached results
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
