//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file calibration.hpp
/// @brief The size of the work from which the GPU is faster, measured on a machine and kept in a file.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/environment.hpp>
#include <gpu/once_warner.hpp>

#include <cstdint>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace lsfm {

/// @brief The crossover of an operation the GPU never beats, so mode auto keeps an input on the CPU.
constexpr std::uint64_t kNeverPixels = std::numeric_limits<std::uint64_t>::max();

/// @brief The share of the CPU time the GPU time must not exceed for the GPU to count as faster.
constexpr double kGpuWinMargin = 0.95;

/// @brief One timed run of an operation on both backends.
struct CalibrationSample {
  /// @brief The size: pixels of an image, line pairs of a `filter.*` operation, of `match.stereo` and of
  /// `match.motion`, descriptor pairs of any other `match.*` one, sampled pixels of an `lbd.*` one, or sampled
  /// positions of an `lr.*` one
  std::uint64_t pixels = 0;
  double cpu_ms = 0.0;  ///< @brief The CPU's time for one run, in milliseconds
  double gpu_ms = 0.0;  ///< @brief The GPU's time for one run, with the copies to and from it, in milliseconds

  /// @brief Whether two samples hold the same numbers.
  /// @param other The sample to compare with.
  /// @return True when the size and both times are equal.
  [[nodiscard]] bool operator==(const CalibrationSample& other) const {
    return pixels == other.pixels && cpu_ms == other.cpu_ms && gpu_ms == other.gpu_ms;
  }
};

/// @brief The size from which the GPU is faster, in a set of samples.
///
/// It is the smallest sampled size from which the GPU time is at most `kGpuWinMargin` of the CPU
/// time at that size and at every larger sampled size, and `kNeverPixels` where that does not hold at
/// the largest size. The order of the samples does not matter; two samples of one size are refused.
/// @param samples The timed runs; at least one.
/// @return The crossover, in the unit of the samples' sizes.
/// @throws std::invalid_argument When there is no sample, two samples have the same size, or a time is not a
/// positive finite number.
[[nodiscard]] std::uint64_t find_crossover(std::vector<CalibrationSample> samples);

/// @brief What a calibration holds for one operation: its samples and the crossover found in them.
struct CalibrationEntry {
  std::vector<CalibrationSample> samples{};  ///< @brief The timed runs, in ascending order of size
  std::uint64_t min_pixels = kNeverPixels;   ///< @brief The crossover of the samples

  /// @brief Whether two entries hold the same numbers.
  /// @param other The entry to compare with.
  /// @return True when the samples and the crossover are equal.
  [[nodiscard]] bool operator==(const CalibrationEntry& other) const {
    return min_pixels == other.min_pixels && samples == other.samples;
  }
};

/// @brief The timed runs of the operations of one device, and the crossover of each.
class Calibration {
 public:
  /// @brief An empty calibration of no device, which holds no operation.
  Calibration() = default;

  /// @brief An empty calibration of a device.
  /// @param device The device the samples are taken on; its name and compute capability identify it.
  explicit Calibration(CudaDevice device);

  /// @brief The device the samples were taken on.
  /// @return The device.
  [[nodiscard]] const CudaDevice& device() const { return device_; }

  /// @brief Record the samples of an operation, replacing earlier ones, and the crossover found in them.
  /// @param operation The operation's name, such as `gradient.sobel.3`.
  /// @param samples The timed runs; at least one.
  /// @throws std::invalid_argument When `find_crossover` rejects the samples.
  void set_samples(const std::string& operation, std::vector<CalibrationSample> samples);

  /// @brief The crossover of an operation.
  /// @param operation The operation's name.
  /// @return The crossover, in the unit of the samples' sizes, `kNeverPixels` included, or nothing for an operation not
  /// recorded.
  [[nodiscard]] std::optional<std::uint64_t> min_pixels(const std::string& operation) const;

  /// @brief Every operation recorded, by name.
  /// @return The entries.
  [[nodiscard]] const std::map<std::string, CalibrationEntry>& entries() const { return entries_; }

  /// @brief Whether the calibration was taken on a device, by name and compute capability.
  /// @param device The device to compare with.
  /// @return True when the name and both capability numbers are equal.
  [[nodiscard]] bool matches(const CudaDevice& device) const;

  /// @brief The calibration as JSON text: the format version, the device and, per operation, the samples and the
  /// crossover (a size, or the string `never`).
  /// @return The text.
  [[nodiscard]] std::string to_json() const;

  /// @brief The calibration a JSON text holds.
  /// @param text What `to_json()` writes.
  /// @return The calibration.
  /// @throws std::runtime_error When the text is not JSON, has another format version or lacks a field.
  [[nodiscard]] static Calibration from_json(const std::string& text);

  /// @brief Write the calibration to a file, creating its directory.
  /// @param path The file.
  /// @throws std::runtime_error When the file cannot be written; the message names it.
  void save(const std::string& path) const;

  /// @brief Read a calibration from a file.
  /// @param path The file.
  /// @return The calibration.
  /// @throws std::runtime_error When the file cannot be read or does not hold a calibration; the message names it.
  [[nodiscard]] static Calibration load(const std::string& path);

  /// @brief Whether two calibrations hold the same device, operations, samples and crossovers.
  /// @param other The calibration to compare with.
  /// @return True when they are equal; the device's memory size and compatibility are not compared.
  [[nodiscard]] bool operator==(const Calibration& other) const;

 private:
  CudaDevice device_{};
  std::map<std::string, CalibrationEntry> entries_{};
};

/// @brief The file the calibration is read from by default.
///
/// The file `LSFM_CALIBRATION` names; else `lsfm/calibration.json` in `XDG_CONFIG_HOME`, in `.config` of
/// `HOME`, or in `APPDATA`, whichever of those variables is set first in that order.
/// @param lookup Reads an environment variable by name.
/// @return The path, or an empty string where no variable names a place.
[[nodiscard]] std::string default_calibration_path(const EnvironmentLookup& lookup);

/// @brief The calibration to apply on this machine: the default file's, when it was measured on the device.
///
/// A file in the per-user place that does not exist is no calibration. A file `LSFM_CALIBRATION` names
/// must exist. A calibration of another device is ignored with a warning printed once. On a machine without a
/// device no file is read and nothing is printed.
/// @param lookup Reads an environment variable by name.
/// @param device The device in use, or nothing where there is none.
/// @param warner Where the warning about another device is printed; none prints nothing.
/// @return The calibration, or nothing where none applies.
/// @throws std::runtime_error When the file cannot be read or is not a calibration; the message names it.
[[nodiscard]] std::optional<Calibration> load_active_calibration(const EnvironmentLookup& lookup,
                                                                 const std::optional<CudaDevice>& device,
                                                                 OnceWarner* warner);

}  // namespace lsfm
