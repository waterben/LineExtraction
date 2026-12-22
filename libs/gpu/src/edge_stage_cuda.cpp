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
#  include "linking_kernel.hpp"
#  include "magnitude_kernel.hpp"
#  include "nms_kernel.hpp"
#  include <gpu/device_memory_pool.hpp>
#  include <opencv2/core/cuda.hpp>

#  include <algorithm>
#  include <cstddef>
#  include <vector>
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
      : device_(device), derivatives_(derivative, smoothing, device), scratch_(cuda_memory(device)) {}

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
    cv::cuda::ensureSizeIsEnough(1, static_cast<int>(img.total()), CV_32SC1, indices_);
    const std::size_t count = compact_nonzero(seed_mask_.ptr<unsigned char>(), seed_mask_.step, img.rows, img.cols,
                                              scratch_, indices_.ptr<int>());
    host_indices_.resize(count);
    if (count > 0) {
      cv::Mat host(1, static_cast<int>(count), CV_32SC1, host_indices_.data());
      indices_.colRange(0, static_cast<int>(count)).download(host);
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

  void link(LinkedMap map, cv::Mat& out) override {
    cv::cuda::setDevice(device_);
    linked_.create(direction_map_.size(), CV_8SC1);
    // The seeds are on the host since `process`, so the buffer of their indices is free for the labels.
    link_edges(as_device_image<const signed char>(direction_map_), as_device_image<const unsigned char>(seed_mask_),
               direction_map_.rows, direction_map_.cols, map, indices_.ptr<int>(),
               as_device_image<signed char>(linked_));
    // One buffer for both maps; only the type of its bytes differs.
    const int type = map == LinkedMap::kBinary ? CV_8UC1 : CV_8SC1;
    cv::cuda::GpuMat(linked_.size(), type, linked_.data, linked_.step).download(out);
  }

  void histogram(double scale, bool single_precision, std::vector<std::size_t>& bins) override {
    cv::cuda::setDevice(device_);
    const int bin_count = static_cast<int>(bins.size());
    cv::cuda::GpuMat counts = zeros(bin_count);
    const auto magnitude = as_device_image<const int>(magnitude_);
    if (single_precision) {
      count_magnitudes(magnitude, magnitude_.rows, magnitude_.cols, static_cast<float>(scale), bin_count,
                       counts.ptr<int>());
    } else {
      count_magnitudes(magnitude, magnitude_.rows, magnitude_.cols, scale, bin_count, counts.ptr<int>());
    }
    cv::Mat host;
    counts.download(host);
    std::copy(host.begin<int>(), host.end<int>(), bins.begin());
  }

  int magnitude_max(int border) override {
    cv::cuda::setDevice(device_);
    cv::cuda::GpuMat max = zeros(1);
    find_magnitude_max(as_device_image<const int>(magnitude_), magnitude_.rows, magnitude_.cols, border,
                       max.ptr<int>());
    cv::Mat host;
    max.download(host);
    return host.at<int>(0, 0);
  }

 private:
  /// @brief The first values of the buffer for reductions, set to 0.
  cv::cuda::GpuMat zeros(int count) {
    cv::cuda::ensureSizeIsEnough(1, count, CV_32SC1, reduced_);
    cv::cuda::GpuMat values = reduced_.colRange(0, count);
    values.setTo(cv::Scalar::all(0));
    return values;
  }

  int device_;
  DeviceDerivatives derivatives_;
  DeviceMemoryPool scratch_;
  cv::cuda::GpuMat magnitude_{};
  cv::cuda::GpuMat direction_map_{};
  cv::cuda::GpuMat seed_mask_{};
  cv::cuda::GpuMat indices_{};  // one row: the seeds' indices in `process`, the labels in `link`
  cv::cuda::GpuMat linked_{};
  cv::cuda::GpuMat reduced_{};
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
