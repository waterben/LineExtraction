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
#include <gpu/device_view.hpp>
#include <imgproc/phase_congruency.hpp>
#include <imgproc/quadrature.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace lsfm {

/// @brief The parameters of the Log-Gabor quadrature filter, with the defaults of `QuadratureLGF`.
struct QuadratureLgfSpec {
  float wavelength = 5;      ///< @brief The wavelength of the filter in pixels, positive
  float sigma_on_f = 0.55F;  ///< @brief The bandwidth, the deviation over the center frequency, positive and not 1
};

/// @brief The filter bank of a switched phase congruency operator.
enum class PhaseCongruencyKind : std::uint8_t {
  kLgf,  ///< @brief The Log-Gabor filters of `PCLgf`
  kSqf   ///< @brief The difference of Poisson filters of `PCSqf`
};

/// @brief The name of a kind, as it appears in an operation name.
/// @param kind The kind.
/// @return `pc_lgf` or `pc_sqf`.
[[nodiscard]] std::string to_string(PhaseCongruencyKind kind);

/// @brief Read a kind from its name.
/// @param name `pc_lgf` or `pc_sqf`, in any case.
/// @return The kind.
/// @throws std::invalid_argument When the name is neither.
[[nodiscard]] PhaseCongruencyKind parse_phase_congruency_kind(const std::string& name);

/// @brief The parameters of a phase congruency operator, with the defaults of `PCLgf` and `PCSqf`.
///
/// Every parameter that is read must be finite; the filter parameters of the other kind are not read.
struct PhaseCongruencySpec {
  PhaseCongruencyKind kind = PhaseCongruencyKind::kLgf;  ///< @brief The filter bank
  int scales = 4;                                        ///< @brief The number of scales, 1 to 16
  float min_wavelength = 3;        ///< @brief `kLgf`: the wavelength of the first scale in pixels, positive
  float wavelength_factor = 2.1F;  ///< @brief `kLgf`: the factor between the wavelengths of scales, positive and not 1
  float sigma_on_f = 0.55F;        ///< @brief `kLgf`: the bandwidth, deviation over center frequency, positive, not 1
  float scale = 1;                 ///< @brief `kSqf`: the scale of the first filter, positive
  float scale_factor = 2;          ///< @brief `kSqf`: the factor between the two Poisson kernels, positive and not 1
  float kernel_spacing = 1;        ///< @brief `kSqf`: the spacing of the frequencies, positive
  float k = 3;                     ///< @brief Deviations of the noise above its mean that are cut off, positive
  float cut_off = 0.5F;            ///< @brief The frequency spread below which a pixel is penalized, positive
  float gain = 10;                 ///< @brief How sharply the frequency spread is weighted, positive
  float deviation_gain = 1.5F;     ///< @brief The weight of the phase deviation, positive
  double noise_method = -1;        ///< @brief -1: from the median, -2: from the Rayleigh mode, >= 0: the threshold
};

/// @brief The operation name of the policy and of the calibration for the quadrature filter.
/// @param spec The filter's parameters.
/// @return `frequency.quadrature_lgf.1`, the 1 being the number of scales.
[[nodiscard]] std::string frequency_operation(const QuadratureLgfSpec& spec);

/// @brief The operation name of the policy and of the calibration for a phase congruency operator.
/// @param spec The operator's parameters; its kind and number of scales make the name.
/// @return `frequency.<kind>.<scales>`, such as `frequency.pc_lgf.4`.
[[nodiscard]] std::string frequency_operation(const PhaseCongruencySpec& spec);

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

  /// @brief The same, with the work on the device on a stream.
  /// @param img A single-channel 8-bit image.
  /// @param stream The stream the upload, the transforms and later downloads run on; it must outlive the reading of
  /// the results.
  /// @throws std::invalid_argument As `process` does.
  void process(const cv::Mat& img, DeviceStream stream);

  /// @brief Filter an image that is on the policy's device, without copying it to the host; see
  /// `SwitchedGradient::process`.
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

/// @brief Phase congruency of 8-bit images that runs where the backend policy says.
///
/// The results, ranges and thresholds are those of `PCLgf<uchar, float>` or `PCSqf<uchar, float>`, as the spec's kind
/// says, which the CPU path runs. A bank of fewer than two scales runs on the CPU in every mode.
/// On a device each result is downloaded when it is first read, so a getter throws `cv::Exception` when that fails;
/// a failure in `process` falls back to the CPU instead.
class SwitchedPhaseCongruency : public PhaseCongruency<uchar, float, float, float, float> {
 public:
  /// @brief Create an operator that decides per image with the policy and this machine's context.
  /// @param spec The operator's parameters.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a parameter of the kind is out of the range `PhaseCongruencySpec` states.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedPhaseCongruency(const PhaseCongruencySpec& spec = PhaseCongruencySpec(),
                                   const BackendPolicy& policy = BackendPolicy());

  /// @brief Create an operator that decides with a given context, which tests and the calibration use.
  /// @param spec The operator's parameters.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the operator.
  /// @throws std::invalid_argument When a parameter of the kind is out of the range `PhaseCongruencySpec` states.
  SwitchedPhaseCongruency(const PhaseCongruencySpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the operator and the device state it holds.
  ~SwitchedPhaseCongruency() override;

  /// @brief An operator holds device state and is not copyable.
  SwitchedPhaseCongruency(const SwitchedPhaseCongruency&) = delete;

  /// @brief An operator holds device state and is not assignable.
  /// @return The operator assigned to; the function is deleted.
  SwitchedPhaseCongruency& operator=(const SwitchedPhaseCongruency&) = delete;

  /// @brief Filter an image on the backend the policy chooses for its size.
  /// @param img A single-channel 8-bit image; a region of a larger one is filtered alone.
  /// @throws std::invalid_argument When the image is not `CV_8UC1` or is empty.
  void process(const cv::Mat& img) override;

  /// @brief The same, with the work on the device on a stream; see `SwitchedQuadratureLgf::process`.
  /// @param img A single-channel 8-bit image.
  /// @param stream The stream the work and later downloads run on; it must outlive the reading of the results.
  /// @throws std::invalid_argument As `process` does.
  void process(const cv::Mat& img, DeviceStream stream);

  /// @brief Filter an image that is on the policy's device; see `SwitchedQuadratureLgf::process`.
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

  /// @brief The parameters of this operator.
  /// @return The spec it was created with.
  [[nodiscard]] const PhaseCongruencySpec& spec() const;

  /// @brief The operation name of the policy and of the calibration.
  /// @return `frequency.<kind>.<scales>`, such as `frequency.pc_lgf.4`.
  [[nodiscard]] const std::string& operation() const;

  /// @brief The even response of the last image.
  /// @return A `CV_32F` image.
  cv::Mat even() const override;

  /// @brief The range of the even response.
  /// @return The range the CPU operator reports.
  [[nodiscard]] GradientRange evenRange() const override;

  /// @brief The magnitude of the odd response of the last image.
  /// @return A `CV_32F` image.
  cv::Mat odd() const override;

  /// @brief Both components of the odd response of the last image.
  /// @param[out] ox The x component.
  /// @param[out] oy The y component.
  void odd(cv::Mat& ox, cv::Mat& oy) const override;

  /// @brief The range of the odd magnitude.
  /// @return The range the CPU operator reports.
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
  /// @return The range the CPU operator reports.
  [[nodiscard]] EnergyRange energyRange() const override;

  /// @brief The local phase, `atan2(even, odd)`.
  /// @return A `CV_32F` image in radians.
  cv::Mat phase() const override;

  /// @brief The range of the phase.
  /// @return From -pi to pi.
  [[nodiscard]] PhaseRange phaseRange() const override;

  /// @brief Phase congruency of the last image, weighted by the frequency spread and cleared of noise.
  /// @return A `CV_32F` image with values from 0 to 1.
  cv::Mat phaseCongruency() const override;

  /// @brief The name of the operator.
  /// @return `switched_pc_lgf` or `switched_pc_sqf`.
  [[nodiscard]] std::string name() const override;

 private:
  struct Impl;                  ///< @brief The CPU operator, the device state and the cached results
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
