//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_edges.hpp"

#if defined(LSFM_WITH_CUDA)
#  include "compaction_kernel.hpp"
#  include "device_derivatives.hpp"
#  include "nms_kernel.hpp"
#  include <gpu/device_memory_pool.hpp>
#  include <opencv2/core/cuda.hpp>
#endif

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

namespace {

template <class T>
DeviceImage<T> as_device_image(const cv::cuda::GpuMat& image) {
  return DeviceImage<T>{const_cast<T*>(image.ptr<T>()), image.step};
}

class CudaDeviceEdges final : public DeviceEdges {
 public:
  CudaDeviceEdges(const cv::Mat& derivative, const cv::Mat& smoothing, int device)
      : derivatives_(derivative, smoothing, device), scratch_(cuda_memory(device)) {}

  void process(const cv::Mat& img,
               const Suppression& suppression,
               cv::Mat& direction_map,
               std::vector<std::size_t>& seeds) override {
    // Makes the device current, for the kernels below too.
    derivatives_.process(img);
    magnitude_.create(img.size(), CV_32SC1);
    direction_map_.create(img.size(), CV_8SC1);
    seed_mask_.create(img.size(), CV_8UC1);
    suppress_on_device(as_device_image<const short>(derivatives_.gx()), as_device_image<const short>(derivatives_.gy()),
                       img.rows, img.cols, suppression, as_device_image<int>(magnitude_),
                       as_device_image<signed char>(direction_map_), as_device_image<unsigned char>(seed_mask_));

    // One row, so its pixels are contiguous.
    cv::cuda::ensureSizeIsEnough(1, static_cast<int>(img.total()), CV_32SC1, seed_indices_);
    const std::size_t count = compact_nonzero(seed_mask_.ptr<unsigned char>(), seed_mask_.step, img.rows, img.cols,
                                              scratch_, seed_indices_.ptr<int>());
    host_indices_.resize(count);
    if (count > 0) {
      cv::Mat host(1, static_cast<int>(count), CV_32SC1, host_indices_.data());
      seed_indices_.colRange(0, static_cast<int>(count)).download(host);
    }
    seeds.assign(host_indices_.begin(), host_indices_.end());
    direction_map_.download(direction_map);
  }

  void fetch(EdgeResult which, cv::Mat& out) const override {
    switch (which) {
      case EdgeResult::kGx:
        derivatives_.gx().download(out);
        break;
      case EdgeResult::kGy:
        derivatives_.gy().download(out);
        break;
      case EdgeResult::kMagnitude:
        magnitude_.download(out);
        break;
    }
  }

 private:
  DeviceDerivatives derivatives_;
  DeviceMemoryPool scratch_;
  cv::cuda::GpuMat magnitude_{};
  cv::cuda::GpuMat direction_map_{};
  cv::cuda::GpuMat seed_mask_{};
  cv::cuda::GpuMat seed_indices_{};
  std::vector<int> host_indices_{};
};

}  // namespace

std::unique_ptr<DeviceEdges> make_device_edges(const cv::Mat& derivative, const cv::Mat& smoothing, int device) {
  return std::make_unique<CudaDeviceEdges>(derivative, smoothing, device);
}

#else

std::unique_ptr<DeviceEdges> make_device_edges(const cv::Mat&, const cv::Mat&, int) { return nullptr; }

#endif

}  // namespace detail
}  // namespace lsfm
