//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "device_lines_state.hpp"
#include <gpu/device_lines.hpp>

#if defined(LSFM_WITH_CUDA)
#  include "device_view_cuda.hpp"
#endif

#include <cstddef>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace lsfm {

static_assert(sizeof(DeviceSegment) == sizeof(detail::FittedRange));
static_assert(offsetof(DeviceSegment, nx) == offsetof(detail::FittedRange, nx));
static_assert(offsetof(DeviceSegment, cy) == offsetof(detail::FittedRange, cy));

namespace {

#if defined(LSFM_WITH_CUDA)

/// @brief Copy the elements a buffer of whole `int`s holds to the host.
template <class T>
std::vector<T> download_elements(const cv::cuda::GpuMat& buffer, int count) {
  std::vector<T> elements(static_cast<std::size_t>(count));
  if (count == 0) return elements;
  const int ints = count * static_cast<int>(sizeof(T) / sizeof(int));
  cv::Mat host(1, ints, CV_32SC1, static_cast<void*>(elements.data()));
  buffer.colRange(0, ints).download(host);
  return elements;
}

DeviceImageView view_of(const cv::cuda::GpuMat& image, int type, int device) {
  return DeviceImageView{image.data, static_cast<std::size_t>(image.step), image.rows, image.cols, type, device};
}

#endif

EdgeSegment as_segment(const detail::PointRange& range) {
  return EdgeSegment(static_cast<std::size_t>(range.begin), static_cast<std::size_t>(range.end));
}

/// @brief Copy points, chains and segments to the host, once.
void copy_to_host(const DeviceLines::State& state) {
  std::call_once(state.copied, [&state] {
    detail::LineChains found;
#if defined(LSFM_WITH_CUDA)
    cv::cuda::setDevice(state.device);
    state.ready.waitForCompletion();
    const detail::DeviceLinesBuffers& buffers = *state.buffers;
    found.points = download_elements<detail::ChainPoint>(buffers.points, state.points);
    found.chains = download_elements<detail::PointRange>(buffers.chains, state.chains);
    found.segments = download_elements<detail::FittedRange>(buffers.segments, state.segments);
#endif
    std::vector<Vec2i> points;
    points.reserve(found.points.size());
    for (const detail::ChainPoint& point : found.points) points.emplace_back(point.x, point.y);
    EdgeSegmentVector chains;
    chains.reserve(found.chains.size());
    for (const detail::PointRange& chain : found.chains) chains.push_back(as_segment(chain));
    EdgeSegmentVector supports;
    supports.reserve(found.segments.size());
    for (const detail::FittedRange& segment : found.segments) supports.push_back(as_segment(segment.range));
    state.host_segments = detail::to_line_segments<float>(found);
    state.host_points = std::move(points);
    state.host_chains = std::move(chains);
    state.host_supports = std::move(supports);
  });
}

}  // namespace

DeviceLines::DeviceLines(std::shared_ptr<const State> state) : state_(std::move(state)) {}

cv::Size DeviceLines::imageSize() const { return state_ ? state_->size : cv::Size(); }

int DeviceLines::device() const { return state_ ? state_->device : 0; }

DeviceStream DeviceLines::stream() const { return state_ ? state_->stream : DeviceStream(); }

int DeviceLines::pointCount() const { return state_ ? state_->points : 0; }

int DeviceLines::chainCount() const { return state_ ? state_->chains : 0; }

int DeviceLines::segmentCount() const { return state_ ? state_->segments : 0; }

#if defined(LSFM_WITH_CUDA)

void DeviceLines::wait() const {
  if (!state_) return;
  cv::cuda::setDevice(state_->device);
  state_->ready.waitForCompletion();
}

void DeviceLines::waitOn(DeviceStream stream) const {
  if (!state_) return;
  cv::cuda::setDevice(state_->device);
  detail::opencv_stream(stream).waitEvent(state_->ready);
}

DeviceImageView DeviceLines::gx() const {
  if (!state_ || !state_->has_gradient) return {};
  return view_of(state_->buffers->gx, CV_16SC1, state_->device);
}

DeviceImageView DeviceLines::gy() const {
  if (!state_ || !state_->has_gradient) return {};
  return view_of(state_->buffers->gy, CV_16SC1, state_->device);
}

DeviceImageView DeviceLines::directionMap() const {
  if (!state_ || !state_->has_gradient) return {};
  return view_of(state_->buffers->direction_map, CV_8SC1, state_->device);
}

DeviceImageView DeviceLines::devicePoints() const {
  if (pointCount() == 0) return {};
  const cv::cuda::GpuMat& points = state_->buffers->points;
  return DeviceImageView{points.data, static_cast<std::size_t>(points.step), 1, pointCount(), CV_16SC2, state_->device};
}

DeviceImageView DeviceLines::deviceChains() const {
  if (chainCount() == 0) return {};
  const cv::cuda::GpuMat& chains = state_->buffers->chains;
  return DeviceImageView{chains.data, static_cast<std::size_t>(chains.step), 1, chainCount(), CV_32SC2, state_->device};
}

const DeviceSegment* DeviceLines::deviceSegments() const {
  if (segmentCount() == 0) return nullptr;
  return reinterpret_cast<const DeviceSegment*>(state_->buffers->segments.data);
}

#else

void DeviceLines::wait() const {}

void DeviceLines::waitOn(DeviceStream) const {}

DeviceImageView DeviceLines::gx() const { return {}; }

DeviceImageView DeviceLines::gy() const { return {}; }

DeviceImageView DeviceLines::directionMap() const { return {}; }

DeviceImageView DeviceLines::devicePoints() const { return {}; }

DeviceImageView DeviceLines::deviceChains() const { return {}; }

const DeviceSegment* DeviceLines::deviceSegments() const { return nullptr; }

#endif

const std::vector<LineSegment<float>>& DeviceLines::lineSegments() const {
  static const std::vector<LineSegment<float>> none;
  if (!state_) return none;
  copy_to_host(*state_);
  return state_->host_segments;
}

const std::vector<Vec2i>& DeviceLines::points() const {
  static const std::vector<Vec2i> none;
  if (!state_) return none;
  copy_to_host(*state_);
  return state_->host_points;
}

const EdgeSegmentVector& DeviceLines::lineSupportSegments() const {
  static const EdgeSegmentVector none;
  if (!state_) return none;
  copy_to_host(*state_);
  return state_->host_supports;
}

const EdgeSegmentVector& DeviceLines::segments() const {
  static const EdgeSegmentVector none;
  if (!state_) return none;
  copy_to_host(*state_);
  return state_->host_chains;
}

}  // namespace lsfm
