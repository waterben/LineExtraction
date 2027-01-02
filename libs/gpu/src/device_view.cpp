//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/detail/device_view_check.hpp>
#include <gpu/detail/owned_stream.hpp>

#if defined(LSFM_WITH_CUDA)
#  include "device_pointer.hpp"
#  include "device_view_cuda.hpp"
#endif

#include <stdexcept>

namespace lsfm {
namespace detail {

void check_device_image(const DeviceImageView& image, int device, const std::string& who) {
  if (image.data == nullptr || image.rows <= 0 || image.cols <= 0 || image.type != CV_8UC1 ||
      image.step < static_cast<std::size_t>(image.cols)) {
    throw std::invalid_argument(who +
                                " needs a device image of one 8-bit channel that is not empty, with rows of at "
                                "least its width");
  }
  if (image.device != device) {
    throw std::invalid_argument(who + " runs on CUDA device " + std::to_string(device) +
                                ", and the image is on device " + std::to_string(image.device));
  }
#if defined(LSFM_WITH_CUDA)
  const int found = device_of_pointer(image.data);
  if (found != device) {
    throw std::invalid_argument(who + " got a device image whose memory is not on CUDA device " +
                                std::to_string(device));
  }
#else
  throw std::invalid_argument(who + " takes no device image, since this build has no CUDA");
#endif
}

#if defined(LSFM_WITH_CUDA)

namespace {

// cudaStreamNonBlocking, a name of a header this file does not include.
constexpr std::size_t kNonBlocking = 1;

}  // namespace

struct OwnedDeviceStream::Impl {
  cv::cuda::Stream stream{kNonBlocking};
};

OwnedDeviceStream::OwnedDeviceStream(int device) : impl_() {
  // The stream belongs to the device that is current when it is made.
  cv::cuda::setDevice(device);
  impl_ = std::make_unique<Impl>();
}

DeviceStream OwnedDeviceStream::stream() const { return DeviceStream(impl_->stream.cudaPtr()); }

cv::Mat download_device_image(const DeviceImageView& image, DeviceStream stream) {
  cv::cuda::setDevice(image.device);
  cv::Mat host;
  cv::cuda::Stream on = opencv_stream(stream);
  as_gpu_mat(image).download(host, on);
  on.waitForCompletion();
  return host;
}

#else

struct OwnedDeviceStream::Impl {};

OwnedDeviceStream::OwnedDeviceStream(int) : impl_() {}

DeviceStream OwnedDeviceStream::stream() const { return DeviceStream(); }

cv::Mat download_device_image(const DeviceImageView&, DeviceStream) { return cv::Mat(); }

#endif

OwnedDeviceStream::~OwnedDeviceStream() = default;

}  // namespace detail
}  // namespace lsfm
