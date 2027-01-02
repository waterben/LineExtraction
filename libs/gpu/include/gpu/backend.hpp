//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file backend.hpp
/// @brief The runtime switch between the CPU and CUDA: the policy and the choice it makes.
///
/// The header names no CUDA type, and every function exists in a build without CUDA,
/// where the GPU is never available.

#pragma once

#include <gpu/environment.hpp>
#include <gpu/once_warner.hpp>

#include <cstdint>
#include <optional>
#include <string>

namespace lsfm {

class Calibration;

/// @brief What a caller asks for.
enum class BackendMode {
  kAuto,  ///< @brief The GPU where it pays: a usable device and either an input on it or enough pixels
  kCpu,   ///< @brief Always the CPU
  kCuda   ///< @brief The GPU, or the CPU with a warning where there is no usable device
};

/// @brief Where a piece of work runs.
enum class Backend {
  kCpu,  ///< @brief The CPU
  kCuda  ///< @brief The GPU, through CUDA
};

/// @brief The name of a mode: `auto`, `cpu` or `cuda`.
/// @param mode The mode.
/// @return Its name.
[[nodiscard]] std::string to_string(BackendMode mode);

/// @brief The mode a name stands for, ignoring case.
/// @param name `auto`, `cpu` or `cuda`.
/// @return The mode.
/// @throws std::invalid_argument When the name is none of the three.
[[nodiscard]] BackendMode parse_backend_mode(const std::string& name);

/// @brief The default image size, in pixels, from which mode auto uses the GPU for an input on the CPU.
///
/// 320x240, the smallest measured size at which every calibrated image operation was faster on the
/// GPU, with the copies counted, on both measured cards (GTX 1060 and RTX A3000 Laptop). It
/// holds until a calibration replaces it, which a slower card needs.
constexpr std::uint64_t kDefaultMinPixels = 76800;

/// @brief The threshold of an operation in mode auto without a calibration and with `BackendPolicy::min_pixels` left at
/// its default.
///
/// The CPU's line filters skip most pairs, so the GPU wins them only at sizes far above `kDefaultMinPixels`; they and
/// the line matchers have thresholds of their own, measured on a GTX 1060.
/// @param operation The operation's name, such as `filter.stereo`.
/// @return Its threshold in the unit of its sizes, `kDefaultMinPixels` for an operation without one of its own.
[[nodiscard]] std::uint64_t default_min_pixels(const std::string& operation);

/// @brief The inputs of the decision between the CPU and CUDA that a program or its environment sets.
///
/// `min_pixels` is compared with the size of the work, `Workload::pixels`, so for descriptor matching it counts
/// descriptor pairs, for the line filters and the line matchers line pairs, for the LBD descriptor sampled pixels and
/// for the left-right descriptor sampled positions. One policy sets all these thresholds until a calibration replaces
/// them; left at `kDefaultMinPixels`, it leaves each operation its `default_min_pixels`.
struct BackendPolicy {
  BackendMode mode = BackendMode::kAuto;         ///< @brief What the caller asks for
  std::uint64_t min_pixels = kDefaultMinPixels;  ///< @brief Mode auto's threshold without a calibration
  int device = 0;                                ///< @brief The CUDA device a caller uses

  /// @brief The policy the process's environment sets.
  ///
  /// Reads `LSFM_BACKEND` (`auto`, `cpu` or `cuda`), `LSFM_MIN_PIXELS` and `LSFM_CUDA_DEVICE` (non-negative
  /// integers), and leaves a field at its default where its variable is not set.
  /// @return The policy.
  /// @throws std::invalid_argument When a variable is set to something else; the message names it and its value.
  [[nodiscard]] static BackendPolicy from_environment();

  /// @brief The policy the variables of a lookup set, as `from_environment()` reads them.
  /// @param lookup Reads a variable by name.
  /// @return The policy.
  /// @throws std::invalid_argument When a variable is set to something else; the message names it and its value.
  [[nodiscard]] static BackendPolicy from_environment(const EnvironmentLookup& lookup);
};

/// @brief One piece of work whose backend is to be chosen.
struct Workload {
  std::string operation{};  ///< @brief The operation's name, such as `gradient.sobel.3`, the key of a calibration
  /// @brief Its size: pixels of an image, line pairs of a `filter.*` operation, of `match.stereo` and of
  /// `match.motion`, descriptor pairs of any other `match.*` one, sampled pixels of an `lbd.*` one, or sampled
  /// positions of an `lr.*` one
  std::uint64_t pixels = 0;
  bool on_device = false;  ///< @brief True when its input already lives on the GPU
};

/// @brief What the machine and the build offer, which the choice depends on besides the policy.
struct BackendContext {
  bool cuda_usable = false;      ///< @brief True when this build has CUDA and the policy's device can run it
  OnceWarner* warner = nullptr;  ///< @brief Where a fallback is reported, once; none reports nothing
  const Calibration* calibration = nullptr;  ///< @brief Measured crossovers of this device, or none

  /// @brief What this machine and build offer for the device of a policy.
  ///
  /// Mode cpu touches no GPU and offers none. Otherwise it reads the device, and the calibration file of
  /// `default_calibration_path` where it matches the device (mode auto only; mode cuda forces the GPU and reads
  /// no file), once per device and process: a later change to
  /// the environment or the file is not seen. Warnings go to `std::cerr`, once each.
  /// @param policy The policy whose device is probed.
  /// @return A context that stays valid for the life of the process.
  /// @throws std::runtime_error When the calibration file cannot be read or is not a calibration.
  [[nodiscard]] static BackendContext detect(const BackendPolicy& policy);
};

/// @brief The backend chosen for a piece of work, and why.
struct BackendChoice {
  Backend backend = Backend::kCpu;  ///< @brief Where the work runs
  std::string reason{};             ///< @brief One sentence saying why, for logs and tests
};

/// @brief Choose the backend of one piece of work.
///
/// Mode cpu is the CPU. Mode cuda is CUDA where the context has a usable device and the CPU
/// otherwise, with a warning through the context's warner. Mode auto is the CPU without a usable device, CUDA for an
/// input already on the GPU, and otherwise CUDA exactly when the size reaches the operation's threshold: its crossover
/// in the context's calibration, else `policy.min_pixels` where that is not `kDefaultMinPixels`, else
/// `default_min_pixels`.
/// @param policy What the caller asks for and the default threshold.
/// @param work The piece of work.
/// @param context What the machine and the build offer.
/// @return The backend and the reason for it.
[[nodiscard]] BackendChoice choose_backend(const BackendPolicy& policy,
                                           const Workload& work,
                                           const BackendContext& context);

/// @brief Choose the backend of one piece of work on this machine.
/// @param policy What the caller asks for and the default threshold.
/// @param work The piece of work.
/// @return The backend and the reason, from `choose_backend(policy, work, BackendContext::detect(policy))`.
/// @throws std::runtime_error As `BackendContext::detect` does.
[[nodiscard]] BackendChoice choose_backend(const BackendPolicy& policy, const Workload& work);

/// @brief A CUDA device, as far as the switch needs to know it.
struct CudaDevice {
  std::string name{};              ///< @brief The device's name, as the driver reports it
  int major = 0;                   ///< @brief Major number of the compute capability
  int minor = 0;                   ///< @brief Minor number of the compute capability
  std::uint64_t total_memory = 0;  ///< @brief Global memory in bytes
  bool compatible = false;         ///< @brief True when this build has kernels the device can run
};

/// @brief The number of CUDA devices the process can use.
/// @return The count; 0 in a build without CUDA, without a driver or after any CUDA error.
[[nodiscard]] int cuda_device_count();

/// @brief One CUDA device.
/// @param index The device's index.
/// @return The device, or nothing where the index is not below `cuda_device_count()` or the build has no CUDA.
[[nodiscard]] std::optional<CudaDevice> cuda_device(int index);

/// @brief Whether a device exists and this build can run on it.
/// @param device The device's index.
/// @return True when `cuda_device(device)` exists and is compatible.
[[nodiscard]] bool cuda_available(int device = 0);

}  // namespace lsfm
