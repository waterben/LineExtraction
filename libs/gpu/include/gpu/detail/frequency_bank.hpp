//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file frequency_bank.hpp
/// @brief The filters a switched frequency operator puts on a device, built on the host.
///
/// An implementation detail of `lib_gpu`, in the include tree so that a test can apply a bank without a device.

#pragma once

#include <gpu/frequency.hpp>
#include <opencv2/core.hpp>

#include <vector>

namespace lsfm {
namespace detail {

/// @brief The even and the odd filter of one scale, both in the frequency domain at the DFT size.
struct FrequencyScale {
  cv::Mat even{};  ///< @brief The even filter, `CV_32F`, which scales the spectrum
  cv::Mat odd{};   ///< @brief The odd filter, `CV_32FC2`, which multiplies the spectrum as complex numbers
};

/// @brief The filters of one image size.
struct FrequencyBank {
  cv::Size image{};                      ///< @brief The size of the images the bank filters
  cv::Size dft{};                        ///< @brief The size of the transform, to which an image is padded
  std::vector<FrequencyScale> scales{};  ///< @brief The filters of each scale
  bool swap_odd = false;                 ///< @brief True when x is the imaginary part of the odd response, not the real
};

/// @brief Build the bank of the Log-Gabor quadrature filter with `QuadratureLGF::createFilter`.
/// @param image The size of the images to filter.
/// @param spec The filter's parameters.
/// @return A bank of one scale, its DFT size the one `QuadratureLGF` uses.
[[nodiscard]] FrequencyBank make_quadrature_lgf_bank(const cv::Size& image, const QuadratureLgfSpec& spec);

}  // namespace detail
}  // namespace lsfm
