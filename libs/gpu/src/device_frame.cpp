//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_frame_buffers.hpp"
#include "device_view_cuda.hpp"
#include <gpu/backend.hpp>
#include <gpu/detail/device_frame.hpp>

#include <memory>
#include <stdexcept>
#include <string>

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

DeviceFrame::DeviceFrame(int device) : impl_() {
  const int devices = cuda_device_count();
  if (device < 0 || device >= devices) {
    throw std::out_of_range("DeviceFrame: no CUDA device " + std::to_string(device) + ", the machine has " +
                            std::to_string(devices));
  }
  // The stream belongs to the device that is current when it is made.
  cv::cuda::setDevice(device);
  impl_ = std::make_unique<Impl>(device);
}

DeviceFrame::~DeviceFrame() {
  if (!impl_) return;
  try {
    impl_->stream.waitForCompletion();
  } catch (const cv::Exception&) {
    // A device that failed copies nothing any more, so the buffers can go.
    impl_.reset();
  }
}

void DeviceFrame::start_upload(const cv::Mat& image) {
  CV_Assert(!image.empty() && image.dims == 2 && image.type() == CV_8UC1);
  Impl& frame = *impl_;
  cv::cuda::setDevice(frame.device);
  // An earlier upload nobody waited for may still read the buffer.
  frame.stream.waitForCompletion();
  // Before `create` frees the memory it points to.
  frame.host.release();
  frame.pinned.create(image.rows, image.cols, CV_8UC1);
  frame.host = frame.pinned.createMatHeader();
  image.copyTo(frame.host);
  frame.image.create(image.size(), CV_8UC1);
  frame.image.upload(frame.host, frame.stream);
  // Windows collects commands before it hands them to the device; asking for the state sends them off.
  static_cast<void>(frame.stream.queryIfComplete());
}

void DeviceFrame::start_copy(const DeviceImageView& image, DeviceStream stream) {
  Impl& frame = *impl_;
  cv::cuda::setDevice(frame.device);
  frame.stream.waitForCompletion();
  frame.host.release();
  frame.image.create(image.rows, image.cols, CV_8UC1);
  cv::cuda::Stream on = opencv_stream(stream);
  as_gpu_mat(image).copyTo(frame.image, on);
  // The frame's stream waits for the copy, which the caller's stream does in its own time.
  cv::cuda::Event copied;
  copied.record(on);
  frame.stream.waitEvent(copied);
  static_cast<void>(on.queryIfComplete());
}

cv::Mat DeviceFrame::download() {
  Impl& frame = *impl_;
  cv::cuda::setDevice(frame.device);
  frame.stream.waitForCompletion();
  cv::Mat out;
  frame.image.download(out);
  return out;
}

void DeviceFrame::wait() { impl_->stream.waitForCompletion(); }

const cv::Mat& DeviceFrame::host() const { return impl_->host; }

#else

struct DeviceFrame::Impl {
  cv::Mat host{};
};

DeviceFrame::DeviceFrame(int device) : impl_() {
  throw std::out_of_range("DeviceFrame: no CUDA device " + std::to_string(device) + ", this build has no CUDA");
}

DeviceFrame::~DeviceFrame() = default;

void DeviceFrame::start_upload(const cv::Mat&) {}

void DeviceFrame::start_copy(const DeviceImageView&, DeviceStream) {}

cv::Mat DeviceFrame::download() { return cv::Mat(); }

void DeviceFrame::wait() {}

const cv::Mat& DeviceFrame::host() const { return impl_->host; }

#endif

}  // namespace detail
}  // namespace lsfm
