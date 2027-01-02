//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file frequency_bank.hpp
/// @brief The filters a switched frequency operator puts on a device, built on the host.
///
/// An implementation detail of `lib_gpu`, in the include tree so that a test and the benchmark's multi-threaded
/// CPU baseline can apply a bank without a device.

#pragma once

#include <gpu/frequency.hpp>
#include <opencv2/core.hpp>

#include <optional>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief The even and the odd filter of one scale, both in the frequency domain at the DFT size.
struct FrequencyScale {
  cv::Mat even{};  ///< @brief The even filter, `CV_32F`, which scales the spectrum
  cv::Mat odd{};   ///< @brief The odd filter, `CV_32FC2`, which multiplies the spectrum as complex numbers
};

/// @brief What keeps the divisions of the phase congruency away from zero, the value of `PCLgf` and `PCSqf`.
constexpr float kPhaseCongruencyEpsilon = 1e-4F;

/// @brief The noise method that estimates the threshold from the median of the first scale's amplitude.
constexpr double kNoiseMedian = -1;

/// @brief The noise method that estimates the threshold from the Rayleigh mode of the first scale's amplitude.
constexpr double kNoiseRayleigh = -2;

/// @brief How the responses of a phase congruency bank are accumulated into the phase congruency.
struct PhaseCongruencyParameters {
  float scale_factor = 2;              ///< @brief The factor between scales, over which the noise estimate is summed
  float k = 3;                         ///< @brief Deviations of the noise above its mean that are cut off
  float cut_off = 0.5F;                ///< @brief The frequency spread below which a pixel is penalized
  float gain = 10;                     ///< @brief How sharply the frequency spread is weighted
  float deviation_gain = 1.5F;         ///< @brief The weight of the phase deviation
  double noise_method = kNoiseMedian;  ///< @brief `kNoiseMedian`, `kNoiseRayleigh`, or >= 0: the threshold itself
};

/// @brief The filters of one image size.
struct FrequencyBank {
  cv::Size image{};                      ///< @brief The size of the images the bank filters
  cv::Size dft{};                        ///< @brief The size of the transform, to which an image is padded
  std::vector<FrequencyScale> scales{};  ///< @brief The filters of each scale
  bool swap_odd = false;                 ///< @brief True when x is the imaginary part of the odd response, not the real
  /// @brief Set for a phase congruency bank, whose responses are summed over the scales; a quadrature bank has none
  std::optional<PhaseCongruencyParameters> congruency{};
};

/// @brief Build the bank of the Log-Gabor quadrature filter with `QuadratureLGF::createFilter`.
/// @param image The size of the images to filter.
/// @param spec The filter's parameters.
/// @return A bank of one scale, its DFT size the one `QuadratureLGF` uses.
[[nodiscard]] FrequencyBank make_quadrature_lgf_bank(const cv::Size& image, const QuadratureLgfSpec& spec);

/// @brief Build the bank of a phase congruency operator with `PCLgf::logGaborFilter`, or with the filter functions of
/// `QuadratureSF` as `PCSqf` applies them.
/// @param image The size of the images to filter.
/// @param spec The operator's parameters, already validated.
/// @return A bank of `spec.scales` scales with its accumulation parameters.
[[nodiscard]] FrequencyBank make_phase_congruency_bank(const cv::Size& image, const PhaseCongruencySpec& spec);

/// @brief Whether the noise threshold is estimated from the amplitude of the first scale.
/// @param parameters The accumulation parameters.
/// @return True for the noise methods `kNoiseMedian` and `kNoiseRayleigh`.
[[nodiscard]] bool needs_first_amplitude(const PhaseCongruencyParameters& parameters);

/// @brief The noise threshold, as `PCLgf` and `PCSqf` compute it, with their `median` or `rayleighMode`.
/// @param first_amplitude The amplitude of the first scale, a continuous `CV_32F` image; read only when
/// `needs_first_amplitude` says so.
/// @param scales The number of scales.
/// @param parameters The accumulation parameters.
/// @return The energy below which a response counts as noise.
[[nodiscard]] float noise_threshold(const cv::Mat& first_amplitude,
                                    int scales,
                                    const PhaseCongruencyParameters& parameters);

}  // namespace detail
}  // namespace lsfm
