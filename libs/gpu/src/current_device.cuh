//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file current_device.cuh
/// @brief What the `.cu` files share to work on a device of the caller's choice.

#pragma once

#include <cuda_runtime.h>
#include <stdexcept>
#include <string>

namespace lsfm {
namespace detail {

/// @brief The number of CUDA devices the runtime can use.
/// @return The count, 0 without a usable driver.
inline int runtime_device_count() noexcept {
  int count = 0;
  if (cudaGetDeviceCount(&count) != cudaSuccess) {
    // No driver, or a driver the runtime cannot use: the same as no device.
    static_cast<void>(cudaGetLastError());
    return 0;
  }
  return count;
}

/// @brief Throw what a failed CUDA call says, leaving no last error behind.
/// @param status What the call returned.
/// @param stage The stage that made the call, which starts the message.
/// @param action What the call was to do.
/// @throws std::runtime_error When the status is not success.
inline void check(cudaError_t status, const char* stage, const char* action) {
  if (status == cudaSuccess) return;
  static_cast<void>(cudaGetLastError());
  throw std::runtime_error(std::string(stage) + ": cannot " + action + ": " + cudaGetErrorString(status));
}

/// @brief Makes a device the calling thread's current one and gives the caller's back on leaving.
class CurrentDevice {
 public:
  /// @brief Switch to a device.
  /// @param device The device's index.
  explicit CurrentDevice(int device) noexcept {
    switched_ = cudaGetDevice(&previous_) == cudaSuccess && previous_ != device;
    ok_ = cudaSetDevice(device) == cudaSuccess;
  }

  ~CurrentDevice() {
    if (switched_) cudaSetDevice(previous_);
  }

  CurrentDevice(const CurrentDevice&) = delete;
  CurrentDevice& operator=(const CurrentDevice&) = delete;

  /// @brief Whether the device could be made current.
  /// @return False when the switch failed; its error is then the runtime's last one.
  [[nodiscard]] bool ok() const noexcept { return ok_; }

 private:
  int previous_ = 0;
  bool switched_ = false;
  bool ok_ = false;
};

}  // namespace detail
}  // namespace lsfm
