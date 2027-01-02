#include "gpu/backend.hpp"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core.hpp>
#  include <opencv2/core/cuda.hpp>
#endif

namespace lsfm {

#if defined(LSFM_WITH_CUDA)

int cuda_device_count() {
  try {
    return std::max(0, cv::cuda::getCudaEnabledDeviceCount());
  } catch (const cv::Exception&) {
    // No driver, or a driver the runtime cannot use: the same as no device.
    return 0;
  }
}

std::optional<CudaDevice> cuda_device(int index) {
  if (index < 0 || index >= cuda_device_count()) return std::nullopt;
  try {
    const cv::cuda::DeviceInfo info(index);
    CudaDevice device;
    device.name = info.name();
    device.major = info.majorVersion();
    device.minor = info.minorVersion();
    device.total_memory = static_cast<std::uint64_t>(info.totalMemory());
    device.compatible = info.isCompatible();
    return device;
  } catch (const cv::Exception&) {
    return std::nullopt;
  }
}

#else

int cuda_device_count() { return 0; }

std::optional<CudaDevice> cuda_device(int /*index*/) { return std::nullopt; }

#endif

bool cuda_available(int device) {
  const auto info = cuda_device(device);
  return info.has_value() && info->compatible;
}

}  // namespace lsfm
