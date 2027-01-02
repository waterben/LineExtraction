//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/detail/device_line_chains.hpp>
#include <gpu/detail/device_view_check.hpp>

#if defined(LSFM_WITH_CUDA)
#  include "chain_edges.hpp"
#  include "chain_kernel.hpp"
#  include "device_derivatives.hpp"
#  include "device_frame_buffers.hpp"
#  include "device_lines_state.hpp"
#  include "device_view_cuda.hpp"
#  include "lbd_descriptors.hpp"
#  include "lbd_kernel.hpp"
#  include "magnitude_kernel.hpp"
#  include "nms_kernel.hpp"
#  include "segment_kernel.hpp"
#  include <gpu/device_memory_pool.hpp>
#  include <opencv2/core/cuda.hpp>

#  include <chrono>
#  include <cstddef>
#  include <cstdint>
#  include <cstring>
#  include <limits>
#  include <memory>
#  include <optional>
#  include <utility>
#  include <vector>
#else
#  include <stdexcept>
#  include <string>
#endif

namespace lsfm {
namespace detail {

#if defined(LSFM_WITH_CUDA)

namespace {

template <class T>
DeviceImage<T> as_device_image(const cv::cuda::GpuMat& image) {
  return DeviceImage<T>{const_cast<T*>(image.ptr<T>()), image.step};
}

/// @brief A device array of whole `int`s, kept from image to image.
template <class T>
class IntArray {
 public:
  static_assert(sizeof(T) % sizeof(int) == 0);

  T* reserve(int count) {
    CV_Assert(count <= std::numeric_limits<int>::max() / kInts);
    // One row, so the elements are contiguous.
    cv::cuda::ensureSizeIsEnough(1, count * kInts, CV_32SC1, data_);
    return reinterpret_cast<T*>(data_.data);
  }

  /// @brief The elements, in device memory.
  /// @return The first one, or null before the first `reserve`.
  [[nodiscard]] const T* data() const { return reinterpret_cast<const T*>(data_.data); }

  /// @brief Append the first elements to a buffer.
  /// @return The first `int` behind them.
  int copy_to(cv::cuda::GpuMat& buffer, int offset, int count, cv::cuda::Stream& stream) const {
    if (count == 0) return offset;
    cv::cuda::GpuMat target = buffer.colRange(offset, offset + count * kInts);
    const cv::cuda::GpuMat source = data_.colRange(0, count * kInts);
    // Without a stream OpenCV waits for the copy, with one it queues it there.
    if (stream.cudaPtr() == nullptr) {
      source.copyTo(target);
    } else {
      source.copyTo(target, stream);
    }
    return offset + count * kInts;
  }

  /// @brief Read elements back from the host copy of that buffer.
  /// @return The first `int` behind them.
  static int read(const cv::Mat& buffer, int offset, std::vector<T>& out) {
    if (out.empty()) return offset;
    std::memcpy(static_cast<void*>(out.data()), buffer.ptr<int>() + offset, out.size() * sizeof(T));
    return offset + static_cast<int>(out.size()) * kInts;
  }

  static constexpr int kInts = static_cast<int>(sizeof(T) / sizeof(int));

 private:
  cv::cuda::GpuMat data_{};
};

/// @brief Takes the time of the stages one after another, if anyone asks for it.
class StageClock {
 public:
  StageClock(bool enabled, cv::cuda::Stream& stream) : enabled_(enabled), stream_(stream) {}

  /// @brief Wait for the device and store the time since the last call.
  void stop(double& milliseconds) {
    if (!enabled_) return;
    stream_.waitForCompletion();
    const Clock::time_point now = Clock::now();
    milliseconds = std::chrono::duration<double, std::milli>(now - last_).count();
    last_ = now;
  }

 private:
  using Clock = std::chrono::steady_clock;

  bool enabled_;
  cv::cuda::Stream& stream_;
  Clock::time_point last_ = Clock::now();
};

}  // namespace

struct DeviceLineChains::Impl {
  explicit Impl(int index) : device(index), scratch(cuda_memory(index)) {}

  int device;
  DeviceMemoryPool scratch;
  cv::cuda::Stream stream = cv::cuda::Stream::Null();  // of the last detection, which `describe` goes on
  DeviceStream on_stream{};                            // the same, as the kernels take it
  int kernel_size = 0;                                 // the taps `derivatives` was made with
  bool has_gradient = false;                           // whether `derivatives` holds the last image's
  std::unique_ptr<DeviceDerivatives> derivatives{};
  cv::cuda::GpuMat magnitude{};
  cv::cuda::GpuMat direction_map{};
  cv::cuda::GpuMat seeds{};
  IntArray<ChainPoint> points{};
  IntArray<PointRange> chains{};
  IntArray<PointRange> pieces{};
  IntArray<PointRange> ranges{};
  IntArray<FittedRange> segments{};
  cv::cuda::GpuMat packed{};
  std::vector<int> pixels{};  // of each of the last image's segments
  std::shared_ptr<DeviceLinesPool> results = std::make_shared<DeviceLinesPool>();  // of `detect_to_device`
  // Behind the copies into the last result, which read the work buffers and may still run on another stream.
  std::optional<cv::cuda::Event> result_copied{};
};

DeviceLineChains::DeviceLineChains(int device) : impl_(std::make_unique<Impl>(device)) {}

LineChains DeviceLineChains::detect(const cv::Mat& image,
                                    const ChainSettings& settings,
                                    ChainTimes* times,
                                    DeviceStream stream) {
  check_chain_image(image);
  CV_Assert(!image.isSubmatrix());
  return find(image.size(), settings, times, stream, [&](DeviceDerivatives& derivatives, cv::cuda::Stream& on) {
    if (on.cudaPtr() == nullptr) {
      derivatives.process(image);
    } else {
      derivatives.process(image, on);
    }
  });
}

LineChains DeviceLineChains::detect(const DeviceImageView& image,
                                    const ChainSettings& settings,
                                    ChainTimes* times,
                                    DeviceStream stream) {
  check_device_image(image, impl_->device, "LsdChains");
  CV_Assert(image.rows <= std::numeric_limits<short>::max() && image.cols <= std::numeric_limits<short>::max());
  return find(cv::Size(image.cols, image.rows), settings, times, stream,
              [&](DeviceDerivatives& derivatives, cv::cuda::Stream& on) {
                const cv::cuda::GpuMat wrapped = as_gpu_mat(image);
                if (on.cudaPtr() == nullptr) {
                  derivatives.process(wrapped);
                } else {
                  derivatives.process(wrapped, on);
                }
              });
}

LineChains DeviceLineChains::detect(DeviceFrame& frame,
                                    const ChainSettings& settings,
                                    ChainTimes* times,
                                    DeviceStream stream) {
  CV_Assert(frame.impl_->device == impl_->device);
  const cv::Size size = frame.impl_->image.size();
  CV_Assert(size.width > 0 && size.height > 0);
  return find(size, settings, times, stream, [&](DeviceDerivatives& derivatives, cv::cuda::Stream& on) {
    frame.wait();
    if (on.cudaPtr() == nullptr) {
      derivatives.process(frame.impl_->image);
    } else {
      derivatives.process(frame.impl_->image, on);
    }
  });
}

DeviceLines DeviceLineChains::detect_to_device(const cv::Mat& image,
                                               const ChainSettings& settings,
                                               DeviceStream stream) {
  check_chain_image(image);
  CV_Assert(!image.isSubmatrix());
  DeviceLines result;
  static_cast<void>(find(
      image.size(), settings, nullptr, stream,
      [&](DeviceDerivatives& derivatives, cv::cuda::Stream& on) {
        if (on.cudaPtr() == nullptr) {
          derivatives.process(image);
        } else {
          derivatives.process(image, on);
        }
      },
      &result));
  return result;
}

DeviceLines DeviceLineChains::detect_to_device(const DeviceImageView& image,
                                               const ChainSettings& settings,
                                               DeviceStream stream) {
  check_device_image(image, impl_->device, "LsdChains");
  CV_Assert(image.rows <= std::numeric_limits<short>::max() && image.cols <= std::numeric_limits<short>::max());
  DeviceLines result;
  static_cast<void>(find(
      cv::Size(image.cols, image.rows), settings, nullptr, stream,
      [&](DeviceDerivatives& derivatives, cv::cuda::Stream& on) {
        const cv::cuda::GpuMat wrapped = as_gpu_mat(image);
        if (on.cudaPtr() == nullptr) {
          derivatives.process(wrapped);
        } else {
          derivatives.process(wrapped, on);
        }
      },
      &result));
  return result;
}

DeviceLines DeviceLineChains::make_result(cv::Size size, int points, int chains, int segments, bool has_gradient) {
  Impl& device = *impl_;
  cv::cuda::Stream& on = device.stream;
  auto state = std::make_shared<DeviceLines::State>();
  state->size = size;
  state->device = device.device;
  state->stream = device.on_stream;
  state->has_gradient = has_gradient;
  state->points = points;
  state->chains = chains;
  state->segments = segments;
  state->buffers = device.results->take();
  DeviceLinesBuffers& buffers = *state->buffers;
  // Without a stream OpenCV waits for each copy, with one it queues it there.
  const auto copy = [&on](const cv::cuda::GpuMat& from, cv::cuda::GpuMat& to) {
    if (on.cudaPtr() == nullptr) {
      from.copyTo(to);
    } else {
      from.copyTo(to, on);
    }
  };
  if (has_gradient) {
    copy(device.derivatives->gx(), buffers.gx);
    copy(device.derivatives->gy(), buffers.gy);
    copy(device.direction_map, buffers.direction_map);
  }
  const auto fill = [&on](const auto& array, cv::cuda::GpuMat& to, int count, int ints) {
    if (count == 0) return;
    cv::cuda::ensureSizeIsEnough(1, count * ints, CV_32SC1, to);
    array.copy_to(to, 0, count, on);
  };
  fill(device.points, buffers.points, points, IntArray<ChainPoint>::kInts);
  fill(device.chains, buffers.chains, chains, IntArray<PointRange>::kInts);
  fill(device.segments, buffers.segments, segments, IntArray<FittedRange>::kInts);
  state->ready.record(on);
  device.result_copied = state->ready;
  return DeviceLines(std::move(state));
}

template <class Derive>
LineChains DeviceLineChains::find(cv::Size size_,
                                  const ChainSettings& settings,
                                  ChainTimes* times,
                                  DeviceStream stream,
                                  Derive derive,
                                  DeviceLines* keep) {
  check_split_settings(settings);
  check_max_gap(settings.max_gap);
  const ChainEdgeSetup setup = chain_edge_setup(settings);
  ChainTimes measured;
  if (times != nullptr) *times = measured;
  Impl& device = *impl_;
  device.pixels.clear();
  device.has_gradient = false;
  if (is_all_frame(size_) && keep == nullptr) return LineChains{};

  cv::cuda::setDevice(device.device);
  device.stream = opencv_stream(stream);
  device.on_stream = stream;
  cv::cuda::Stream& on = device.stream;
  const StreamHandle handle = stream_handle(stream);
  // The work buffers are written below; a copy out of them on another stream has to be done first.
  if (device.result_copied) on.waitEvent(*device.result_copied);
  if (is_all_frame(size_)) {
    *keep = make_result(size_, 0, 0, 0, false);
    return LineChains{};
  }
  if (device.kernel_size != settings.kernel_size) {
    device.derivatives = std::make_unique<DeviceDerivatives>(setup.derivative, setup.smoothing, device.device);
    device.kernel_size = settings.kernel_size;
  }

  StageClock clock(times != nullptr, on);
  derive(*device.derivatives, on);
  device.has_gradient = true;
  device.magnitude.create(size_, CV_32SC1);
  device.direction_map.create(size_, CV_8SC1);
  device.seeds.create(size_, CV_8UC1);
  const auto gx = as_device_image<const short>(device.derivatives->gx());
  const auto gy = as_device_image<const short>(device.derivatives->gy());
  square_magnitude(gx, gy, size_.height, size_.width, as_device_image<int>(device.magnitude), handle);
  Suppression suppression;
  suppression.low = setup.low;
  suppression.high = setup.high;
  suppress_on_device(gx, gy, size_.height, size_.width, suppression, as_device_image<const int>(device.magnitude),
                     as_device_image<signed char>(device.direction_map), as_device_image<unsigned char>(device.seeds),
                     handle);
  clock.stop(measured.edges);

  const int size = size_.height * size_.width;
  ChainPoint* const points = device.points.reserve(size);
  PointRange* const chains = device.chains.reserve(size / 2);
  const ChainCounts counts =
      link_on_device(as_device_image<const signed char>(device.direction_map),
                     as_device_image<const int>(device.magnitude), size_.height, size_.width, settings.min_pixels,
                     settings.max_gap, setup.high, device.scratch, points, chains, handle);
  clock.stop(measured.link);

  LineChains out;
  int range_total = 0;
  if (counts.points > 0) {
    const PointRange* pieces = chains;
    int piece_count = counts.chains;
    if (settings.corner_rule) {
      PointRange* const cut = device.pieces.reserve(counts.points);
      piece_count = cut_on_device(points, counts.points, chains, counts.chains, device.scratch, cut, handle);
      pieces = cut;
    }
    PointRange* const ranges = device.ranges.reserve(counts.points);
    const int range_count = split_on_device(points, counts.points, pieces, piece_count, settings.min_pixels,
                                            settings.error_distance, device.scratch, ranges, handle);
    clock.stop(measured.split);

    FittedRange* const segments = device.segments.reserve(range_count);
    fit_on_device(points, counts.points, ranges, range_count, device.scratch, segments, handle);
    clock.stop(measured.fit);
    range_total = range_count;
  }

  if (keep != nullptr) {
    *keep = make_result(size_, counts.points, counts.points > 0 ? counts.chains : 0, range_total, true);
  } else if (counts.points > 0) {
    const int range_count = range_total;

    out.points.resize(static_cast<std::size_t>(counts.points));
    out.chains.resize(static_cast<std::size_t>(counts.chains));
    out.segments.resize(static_cast<std::size_t>(range_count));
    const std::int64_t total = static_cast<std::int64_t>(counts.points) * IntArray<ChainPoint>::kInts +
                               static_cast<std::int64_t>(counts.chains) * IntArray<PointRange>::kInts +
                               static_cast<std::int64_t>(range_count) * IntArray<FittedRange>::kInts;
    CV_Assert(total <= std::numeric_limits<int>::max());
    const int ints = static_cast<int>(total);
    cv::cuda::ensureSizeIsEnough(1, ints, CV_32SC1, device.packed);
    int offset = device.points.copy_to(device.packed, 0, counts.points, on);
    offset = device.chains.copy_to(device.packed, offset, counts.chains, on);
    device.segments.copy_to(device.packed, offset, range_count, on);
    cv::Mat host;
    if (handle == nullptr) {
      device.packed.colRange(0, ints).download(host);
    } else {
      device.packed.colRange(0, ints).download(host, on);
      on.waitForCompletion();
    }
    offset = IntArray<ChainPoint>::read(host, 0, out.points);
    offset = IntArray<PointRange>::read(host, offset, out.chains);
    IntArray<FittedRange>::read(host, offset, out.segments);
    clock.stop(measured.download);

    device.pixels.reserve(out.segments.size());
    for (const FittedRange& segment : out.segments) {
      device.pixels.push_back(segment.range.end - segment.range.begin);
    }
  }
  if (times != nullptr) *times = measured;
  return out;
}

ChainGradient DeviceLineChains::gradient() {
  Impl& device = *impl_;
  ChainGradient host;
  if (!device.has_gradient) return host;
  cv::cuda::setDevice(device.device);
  if (device.on_stream.handle() == nullptr) {
    device.derivatives->gx().download(host.dx);
    device.derivatives->gy().download(host.dy);
  } else {
    device.derivatives->gx().download(host.dx, device.stream);
    device.derivatives->gy().download(host.dy, device.stream);
    device.stream.waitForCompletion();
  }
  return host;
}

cv::Mat DeviceLineChains::describe(const LbdBands<float>& bands) {
  Impl& device = *impl_;
  if (device.pixels.empty()) return cv::Mat(0, bands.size(), CV_32FC1);
  cv::cuda::setDevice(device.device);

  const cv::cuda::GpuMat& dx = device.derivatives->gx();
  const auto count = static_cast<int>(device.pixels.size());
  const ChainRegions chains{as_device_image<const short>(dx),
                            as_device_image<const short>(device.derivatives->gy()),
                            dx.rows,
                            dx.cols,
                            device.points.data(),
                            device.segments.data()};
  const LbdWeights weights{bands.bands(), bands.band_width(), bands.local_weights().data(),
                           bands.global_weights().data()};
  cv::Mat sums(count, bands.size(), CV_32FC1);
  lbd_band_sums_of_chains(chains, device.pixels, weights, device.scratch, sums.ptr<float>(),
                          stream_handle(device.on_stream));

  int kept = 0;
  for (int segment = 0; segment != count; ++segment) {
    if (device.pixels[static_cast<std::size_t>(segment)] == 0) continue;
    if (kept != segment) sums.row(segment).copyTo(sums.row(kept));
    ++kept;
  }
  return lbd_descriptors(bands, sums.rowRange(0, kept));
}

#else

struct DeviceLineChains::Impl {};

DeviceLineChains::DeviceLineChains(int device) : impl_() {
  throw std::out_of_range("DeviceLineChains: no CUDA device " + std::to_string(device) + ", this build has no CUDA");
}

LineChains DeviceLineChains::detect(const cv::Mat&, const ChainSettings&, ChainTimes*, DeviceStream) {
  return LineChains{};
}

LineChains DeviceLineChains::detect(const DeviceImageView&, const ChainSettings&, ChainTimes*, DeviceStream) {
  return LineChains{};
}

LineChains DeviceLineChains::detect(DeviceFrame&, const ChainSettings&, ChainTimes*, DeviceStream) {
  return LineChains{};
}

DeviceLines DeviceLineChains::detect_to_device(const cv::Mat&, const ChainSettings&, DeviceStream) {
  return DeviceLines{};
}

DeviceLines DeviceLineChains::detect_to_device(const DeviceImageView&, const ChainSettings&, DeviceStream) {
  return DeviceLines{};
}

ChainGradient DeviceLineChains::gradient() { return ChainGradient{}; }

cv::Mat DeviceLineChains::describe(const LbdBands<float>&) { return cv::Mat(); }

#endif

DeviceLineChains::~DeviceLineChains() = default;

}  // namespace detail
}  // namespace lsfm
