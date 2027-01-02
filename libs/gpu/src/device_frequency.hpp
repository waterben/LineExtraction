//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file device_frequency.hpp
/// @brief The CUDA side of the switched frequency operators, behind an interface that names no CUDA type.

#pragma once

#include <gpu/detail/frequency_bank.hpp>
#include <gpu/device_view.hpp>
#include <opencv2/core.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>

namespace lsfm {
namespace detail {

/// @brief One result of a device frequency operator that can be downloaded, all of them `CV_32F`.
enum class FrequencyResult : std::uint8_t {
  kEven,            ///< @brief The even response
  kOddX,            ///< @brief The x component of the odd response
  kOddY,            ///< @brief The y component of the odd response
  kOdd,             ///< @brief The magnitude of the odd response
  kDirection,       ///< @brief `atan2(oy, ox)` in radians from -pi to pi
  kEnergy,          ///< @brief The magnitude of the odd and the even response
  kPhase,           ///< @brief `atan2(even, odd)` in radians
  kPhaseCongruency  ///< @brief The phase congruency, which only a bank with accumulation parameters has
};

/// @brief The number of values of `FrequencyResult`.
constexpr std::size_t kFrequencyResults = static_cast<std::size_t>(FrequencyResult::kPhaseCongruency) + 1;

/// @brief A filter bank kept on a CUDA device and applied to images there.
class DeviceFrequency {
 public:
  /// @brief Destroy the device state.
  virtual ~DeviceFrequency() = default;

  /// @brief Upload the filters of an image size and make the transform plans for it.
  /// @param bank The filters, built on the host.
  virtual void set_bank(const FrequencyBank& bank) = 0;

  /// @brief Upload an image and compute the responses of the bank on the device.
  /// @param img A single-channel 8-bit host image of the bank's image size.
  /// @param stream The stream the work runs on, which `fetch` takes too.
  virtual void process(const cv::Mat& img, DeviceStream stream) = 0;

  /// @brief Compute the responses of the bank for an image that is on the device.
  /// @param img A view `check_device_image` accepts, of the bank's image size.
  /// @param stream The stream the work runs on, which `fetch` takes too.
  virtual void process(const DeviceImageView& img, DeviceStream stream) = 0;

  /// @brief Download one result of the last `process`, on its stream; a derived result is computed on the device when
  /// first asked for.
  /// @param which The result.
  /// @param[out] out The host image.
  virtual void fetch(FrequencyResult which, cv::Mat& out) = 0;
};

/// @brief Create a device frequency operator.
/// @param device The CUDA device index.
/// @return The operator, or null in a build without CUDA.
[[nodiscard]] std::unique_ptr<DeviceFrequency> make_device_frequency(int device);

}  // namespace detail
}  // namespace lsfm
