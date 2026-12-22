//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file calibrate.hpp
/// @brief Measure where the GPU gradient and frequency operators beat the CPU on this machine and write the file the
/// policy reads.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/calibration.hpp>
#include <gpu/frequency.hpp>
#include <gpu/gradient.hpp>
#include <opencv2/core.hpp>

#include <functional>
#include <iosfwd>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace lsfm {

/// @brief One frequency-domain operator to time: the quadrature filter or a phase congruency operator.
using FrequencyCalibrationSpec = std::variant<QuadratureLgfSpec, PhaseCongruencySpec>;

/// @brief The operation name of the policy and of the calibration for a frequency-domain operator.
/// @param spec The operator.
/// @return The name `frequency_operation` gives for the spec it holds.
[[nodiscard]] std::string frequency_operation(const FrequencyCalibrationSpec& spec);

/// @brief What to measure and how often.
struct CalibrationRequest {
  std::vector<GradientSpec> specs{};  ///< @brief The gradients to time; empty means `default_calibration_specs()`
  std::vector<cv::Size> sizes{};      ///< @brief The image sizes to time; empty means `default_calibration_sizes()`
  int repetitions = 9;                ///< @brief Timed runs of each size; the median is kept
  int device = 0;                     ///< @brief The CUDA device to measure
  /// @brief The frequency operators to time; empty means `default_frequency_calibration_specs()`
  std::vector<FrequencyCalibrationSpec> frequency_specs{};
};

/// @brief The gradients the command times by default: Sobel 3 and 7, Scharr, and Gaussian 7.
/// @return The specs.
[[nodiscard]] std::vector<GradientSpec> default_calibration_specs();

/// @brief The frequency operators the command times by default: the quadrature filter, `pc_lgf` and `pc_sqf`, each
/// with its default parameters.
/// @return The specs.
[[nodiscard]] std::vector<FrequencyCalibrationSpec> default_frequency_calibration_specs();

/// @brief The image sizes the command times by default, from 160x120 (0.02 MP) to 4K, so a GPU that wins from a few
/// tens of thousands of pixels has its crossover inside the sweep.
/// @return Nine sizes in ascending order of pixels.
[[nodiscard]] std::vector<cv::Size> default_calibration_sizes();

/// @brief Where the timings and the device come from, so a test can supply both.
struct CalibrationHost {
  /// @brief Reads a CUDA device by index; empty when there is none.
  std::function<std::optional<CudaDevice>(int)> device{};
  /// @brief Times one gradient on one image size: the CPU and the GPU path, in milliseconds, with the copies.
  std::function<CalibrationSample(const GradientSpec&, const cv::Size&, int repetitions, int device)> time{};
  /// @brief Times one frequency operator on one image size, as `time` does a gradient.
  std::function<CalibrationSample(const FrequencyCalibrationSpec&, const cv::Size&, int repetitions, int device)>
      time_frequency{};
};

/// @brief The host of this machine: its CUDA devices, and timings of `SwitchedGradient`, `SwitchedQuadratureLgf` and
/// `SwitchedPhaseCongruency` in mode cpu and mode cuda.
/// @return The host. Its timers run two warm-up passes before the timed ones, and time each pass from the upload
/// to the last download of every result, so it is what a caller with a host image pays. They throw
/// `std::runtime_error` when a pass of the GPU path did not run on the device.
[[nodiscard]] CalibrationHost machine_calibration_host();

/// @brief Time each gradient at each size and build the calibration of the device.
/// @param request What to measure.
/// @param host The device and the timer.
/// @return A calibration of the device, with one operation per gradient, named as `gradient_operation` names it.
/// @throws std::runtime_error When the host has no device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` is below 1, a size has no pixels, two sizes have the same
/// number of pixels, or the host has no timer for gradients; nothing is timed then.
/// An exception of the host's timer is passed on.
[[nodiscard]] Calibration calibrate_gradient(const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time each frequency operator at each size and add them to the calibration of the device.
/// @param calibration A calibration of the device at `request.device`; it gains one operation per operator, named as
/// `frequency_operation` names it, and is left unchanged when the function throws.
/// @param request What to measure; `specs` is not read.
/// @param host The device and the timer.
/// @throws std::runtime_error When the host has no device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` is below 1, a size has no pixels, two sizes have the same
/// number of pixels, the host has no timer for frequency operators, or the calibration is of another device; nothing is
/// timed then. An exception of the host's timer is passed on.
void calibrate_frequency(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Run the `lsfm_gpu_calibrate` command.
///
/// Options: `--device N`, `--out PATH` (default: the path the policy reads), `--repetitions N`, and
/// `--sizes WxH,WxH,...`. It prints the crossover of each operation and writes the file. When a
/// frequency operator cannot be timed, it reports that on `err`, still writes the operations it could time, and returns
/// 1. When a gradient cannot be timed, it writes no file.
/// @param args The arguments after the program name.
/// @param out Where the report goes.
/// @param err Where the errors go.
/// @param host The device and the timer.
/// @param lookup Reads the environment, for the default path.
/// @return 0 when every operation was timed and written, 1 on a failure that is reported on `err`, 2 on a usage error.
[[nodiscard]] int run_calibrate_command(const std::vector<std::string>& args,
                                        std::ostream& out,
                                        std::ostream& err,
                                        const CalibrationHost& host,
                                        const EnvironmentLookup& lookup);

}  // namespace lsfm
