//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file index_steps.cuh
/// @brief The steps the kernels of the line chains share: a loop over indices, reading a counter, listing ranges.

#pragma once

#include "current_device.cuh"
#include "device_block.cuh"
#include "stream_handle.hpp"
#include <gpu/detail/chain_types.hpp>
#include <thrust/copy.h>
#include <thrust/execution_policy.h>
#include <thrust/iterator/counting_iterator.h>

#include <algorithm>
#include <cstddef>
#include <cuda_runtime.h>
#include <memory_resource>

namespace lsfm {
namespace detail {

constexpr const char* kChainStage = "line chains";

/// @brief Copy from the device to the host on a stream, done when the call returns.
inline cudaError_t copy_to_host(void* target, const void* source, std::size_t bytes, StreamHandle stream) {
  if (stream == nullptr) return cudaMemcpy(target, source, bytes, cudaMemcpyDeviceToHost);
  const cudaError_t started = cudaMemcpyAsync(target, source, bytes, cudaMemcpyDeviceToHost, stream);
  if (started != cudaSuccess) return started;
  return cudaStreamSynchronize(stream);
}

/// @brief Run a body for one index per thread.
template <class Body>
__global__ void visit_index(int count, Body body) {
  const int index = static_cast<int>(blockIdx.x * blockDim.x + threadIdx.x);
  if (index < count) body(index);
}

/// @brief Start a body for every index from 0 on a stream.
/// @tparam Body A type with `__device__ void operator()(int) const`.
/// @param count The number of indices; nothing is started for 0.
/// @param body The body, copied to the device.
/// @param action What the body does, for the error message.
/// @param stream The stream.
/// @throws std::runtime_error When the launch fails.
template <class Body>
void for_each_index(int count, const Body& body, const char* action, StreamHandle stream) {
  constexpr int kThreads = 128;
  if (count <= 0) return;
  visit_index<<<count / kThreads + (count % kThreads != 0 ? 1 : 0), kThreads, 0, stream>>>(count, body);
  check(cudaGetLastError(), kChainStage, action);
}

/// @brief Set every byte of an array on a stream.
template <class T>
void fill_bytes(T* data, int byte, int count, StreamHandle stream) {
  if (count > 0)
    check(cudaMemsetAsync(data, byte, static_cast<std::size_t>(count) * sizeof(T), stream), kChainStage,
          "clear memory");
}

/// @brief Wait for the stream and read one value.
template <class T>
T read_value(const T* data, StreamHandle stream) {
  T value{};
  check(copy_to_host(&value, data, sizeof(T), stream), kChainStage, "read a counter");
  return value;
}

/// @brief The memory for an array whose size changes from image to image.
///
/// The size is rounded up to a power of two, so that the blocks of a pool fit the next image too.
/// @tparam T The element type.
template <class T>
class DeviceArray {
 public:
  DeviceArray(std::pmr::memory_resource& memory, int count) : block_(memory, capacity(count) * sizeof(T)) {}

  [[nodiscard]] T* get() const noexcept { return block_.template as<T>(); }

 private:
  static std::size_t capacity(int count) {
    std::size_t size = 4096;
    while (size < static_cast<std::size_t>(count)) size *= 2;
    return size;
  }

  DeviceBlock block_;
};

/// @brief Whether a range begins at an index.
struct BeginsRange {
  const int* ends = nullptr;

  __host__ __device__ bool operator()(int index) const { return ends[index] != 0; }
};

/// @brief Write the range that begins at a listed index.
struct WriteRange {
  const int* ends = nullptr;
  const int* begins = nullptr;
  PointRange* ranges = nullptr;

  __device__ void operator()(int index) const { ranges[index] = PointRange{begins[index], ends[begins[index]]}; }
};

/// @brief List ranges by ascending begin.
/// @param ends For every point the end of the range that begins there, or 0.
/// @param points The number of points.
/// @param memory Device memory for scratch.
/// @param ranges Receives the ranges.
/// @param stream The stream.
/// @return The number of ranges.
inline int list_ranges(
    const int* ends, int points, std::pmr::memory_resource& memory, PointRange* ranges, StreamHandle stream) {
  const DeviceArray<int> begins(memory, points);
  ScratchAllocator scratch{&memory};
  const auto first = thrust::make_counting_iterator(0);
  const int* const last =
      thrust::copy_if(thrust::cuda::par(scratch).on(stream), first, first + points, begins.get(), BeginsRange{ends});
  const int count = static_cast<int>(last - begins.get());
  for_each_index(count, WriteRange{ends, begins.get(), ranges}, "launch the kernel that lists the ranges", stream);
  return count;
}

}  // namespace detail
}  // namespace lsfm
