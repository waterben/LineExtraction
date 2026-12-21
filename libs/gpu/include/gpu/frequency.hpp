//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file frequency.hpp
/// @brief Frequency-domain operators that run on the CPU or on a CUDA device, as the backend policy decides per image.

#pragma once

#include <gpu/backend.hpp>
#include <imgproc/quadrature.hpp>
#include <opencv2/core.hpp>

#include <memory>
#include <string>

namespace lsfm {

/// @brief The parameters of the Log-Gabor quadrature filter, with the defaults of `QuadratureLGF`.
struct QuadratureLgfSpec {
  float wavelength = 5;      ///< @brief The wavelength of the filter in pixels, positive
  float sigma_on_f = 0.55F;  ///< @brief The bandwidth, the deviation over the center frequency, positive and not 1
};

/// @brief The Log-Gabor quadrature filter of 8-bit images that runs where the backend policy says.
///
/// The results, ranges and thresholds are those of `QuadratureLGF<uchar, float>`, which the CPU path runs.
/// On a device each result is downloaded when it is first read, so a getter throws `cv::Exception` when that fails;
/// a failure in `process` falls back to the CPU instead.
class SwitchedQuadratureLgf : public Quadrature<uchar, float, float, float, float> {
 public:
  /// @brief Create a filter that decides per image with the policy and this machine's context.
  /// @param spec The filter's parameters.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a parameter is not positive and finite, or `sigma_on_f` is 1.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedQuadratureLgf(const QuadratureLgfSpec& spec = QuadratureLgfSpec(),
                                 const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a filter that decides with a given context, which tests and the calibration use.
  /// @param spec The filter's parameters.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the filter.
  /// @throws std::invalid_argument When a parameter is not positive and finite, or `sigma_on_f` is 1.
  SwitchedQuadratureLgf(const QuadratureLgfSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the filter and the device state it holds.
  ~SwitchedQuadratureLgf() override;

  /// @brief A filter holds device state and is not copyable.
  SwitchedQuadratureLgf(const SwitchedQuadratureLgf&) = delete;

  /// @brief A filter holds device state and is not assignable.
  /// @return The filter assigned to; the function is deleted.
  SwitchedQuadratureLgf& operator=(const SwitchedQuadratureLgf&) = delete;

  /// @brief Filter an image on the backend the policy chooses for its size.
  /// @param img A single-channel 8-bit image; a region of a larger one is filtered alone.
  /// @throws std::invalid_argument When the image is not `CV_8UC1` or is empty.
  void process(const cv::Mat& img) override;

  /// @brief The backend of the last `process`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last `process` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The parameters of this filter.
  /// @return The spec it was created with.
  [[nodiscard]] const QuadratureLgfSpec& spec() const;

  /// @brief The operation name of the policy and of the calibration.
  /// @return `frequency.quadrature_lgf.1`, the 1 being the number of scales.
  [[nodiscard]] const std::string& operation() const;

  /// @brief The even response of the last image.
  /// @return A `CV_32F` image.
  cv::Mat even() const override;

  /// @brief The range of the even response.
  /// @return The range the CPU filter reports.
  [[nodiscard]] GradientRange evenRange() const override;

  /// @brief The magnitude of the odd response of the last image.
  /// @return A `CV_32F` image.
  cv::Mat odd() const override;

  /// @brief Both components of the odd response of the last image.
  /// @param[out] ox The x component.
  /// @param[out] oy The y component.
  void odd(cv::Mat& ox, cv::Mat& oy) const override;

  /// @brief The range of the odd magnitude.
  /// @return The range the CPU filter reports.
  [[nodiscard]] MagnitudeRange oddRange() const override;

  /// @brief The direction of the odd response, `atan2(oy, ox)`.
  /// @return A `CV_32F` image in radians, from -pi to pi.
  cv::Mat direction() const override;

  /// @brief The range of the direction.
  /// @return From -pi to pi.
  [[nodiscard]] DirectionRange directionRange() const override;

  /// @brief The local energy, the magnitude of the odd and the even response.
  /// @return A `CV_32F` image.
  cv::Mat energy() const override;

  /// @brief The range of the energy.
  /// @return The range the CPU filter reports.
  [[nodiscard]] EnergyRange energyRange() const override;

  /// @brief The local phase, `atan2(even, odd)`.
  /// @return A `CV_32F` image in radians.
  cv::Mat phase() const override;

  /// @brief The range of the phase.
  /// @return From -pi to pi.
  [[nodiscard]] PhaseRange phaseRange() const override;

  /// @brief The name of the operator.
  /// @return `switched_quadrature_lgf`.
  [[nodiscard]] std::string name() const override;

 private:
  struct Impl;                  ///< @brief The CPU filter, the device state and the cached results
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
