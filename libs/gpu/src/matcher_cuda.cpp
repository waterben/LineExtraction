//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_matcher.hpp"

#if defined(LSFM_WITH_CUDA)
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudafeatures2d.hpp>

#  include <algorithm>
#  include <cstddef>
#  include <stdexcept>
#  include <vector>
#endif

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

namespace {

class CudaDeviceMatcher final : public DeviceMatcher {
 public:
  explicit CudaDeviceMatcher(int device) : device_(device) {
    cv::cuda::setDevice(device_);
    matcher_ = cv::cuda::DescriptorMatcher::createBFMatcher(cv::NORM_L2);
  }

  cv::Mat nearest(const cv::Mat& queries, const cv::Mat& candidates, int k) override {
    cv::cuda::setDevice(device_);
    queries_.upload(queries);
    candidates_.upload(candidates);
    // For k other than 2 the device holds the distance of every pair while it selects.
    matcher_->knnMatchAsync(queries_, candidates_, matches_, k);
    std::vector<std::vector<cv::DMatch>> found;
    matcher_->knnMatchConvert(matches_, found);
    if (found.size() != static_cast<std::size_t>(queries.rows)) {
      throw std::runtime_error("the device matched " + std::to_string(found.size()) + " of " +
                               std::to_string(queries.rows) + " queries");
    }
    cv::Mat neighbors(queries.rows, k, CV_32SC1, cv::Scalar(-1));
    for (int query = 0; query != queries.rows; ++query) {
      const std::vector<cv::DMatch>& matches = found[static_cast<std::size_t>(query)];
      const int count = std::min(k, static_cast<int>(matches.size()));
      for (int i = 0; i != count; ++i) neighbors.at<int>(query, i) = matches[static_cast<std::size_t>(i)].trainIdx;
    }
    return neighbors;
  }

 private:
  int device_;
  cv::Ptr<cv::cuda::DescriptorMatcher> matcher_{};
  cv::cuda::GpuMat queries_{};
  cv::cuda::GpuMat candidates_{};
  cv::cuda::GpuMat matches_{};
};

}  // namespace

std::unique_ptr<DeviceMatcher> make_device_matcher(int device) { return std::make_unique<CudaDeviceMatcher>(device); }

#else

std::unique_ptr<DeviceMatcher> make_device_matcher(int) { return nullptr; }

#endif

}  // namespace detail
}  // namespace lsfm
