//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file kernel_support.cuh
/// @brief What the `.cu` files that work on lines share: the use of a device, the uploads and the launches.

#pragma once

#include "current_device.cuh"
#include "host_image.hpp"
#include "stream_handle.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <stdexcept>
#include <string>

namespace lsfm {
namespace detail {

constexpr int kThreadsPerBlock = 64;  ///< @brief The threads of a block of every launch

/// @brief The most rows of the regions of one launch, unless one region alone has more; each has sums to store.
constexpr std::int64_t kMaxRows = std::int64_t{1} << 20;

/// @brief The most samples of one launch, unless one region alone has more.
///
/// This keeps a launch of lines as long as an image well below the two seconds after which Windows resets a card that
/// drives a display; one thread samples a whole row, so a single line of millions of pixels can still exceed it.
constexpr std::int64_t kMaxSamples = std::int64_t{1} << 28;

/// @brief The index of the calling thread in its launch.
/// @return The index, from 0 on.
__device__ inline std::size_t thread_index() { return static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x; }

/// @brief The blocks that hold a number of threads.
/// @param threads The threads.
/// @return As many blocks of `kThreadsPerBlock` threads as hold them.
inline dim3 blocks_for(std::size_t threads) {
  return dim3(static_cast<unsigned int>((threads + kThreadsPerBlock - 1) / kThreadsPerBlock));
}

/// @brief The end of the regions, or lines, one launch takes.
/// @tparam SamplesOf A function from a region's index to the samples of one of its rows.
/// @param first The first region of the launch.
/// @param count The number of all regions.
/// @param rows The rows of a region.
/// @param samples_of The function.
/// @return The index after the launch's last region, more than `first` where a region is left.
template <class SamplesOf>
std::size_t launch_end(std::size_t first, std::size_t count, int rows, SamplesOf samples_of) {
  std::int64_t all_rows = 0;
  std::int64_t all_samples = 0;
  std::size_t end = first;
  while (end != count) {
    all_rows += rows;
    all_samples += static_cast<std::int64_t>(rows) * samples_of(end);
    if (end != first && (all_rows > kMaxRows || all_samples > kMaxSamples)) break;
    ++end;
  }
  return end;
}

/// @brief Refuse a device the machine does not have.
/// @param device The device's index.
/// @param stage The stage that asks, which starts the message.
/// @throws std::out_of_range When `device` names no CUDA device.
inline void require_device(int device, const char* stage) {
  const int devices = runtime_device_count();
  if (device < 0 || device >= devices) {
    throw std::out_of_range(std::string(stage) + ": no CUDA device " + std::to_string(device) + ", the machine has " +
                            std::to_string(devices));
  }
}

/// @brief Check that a device became the current one and forget the error an earlier, unrelated call left behind.
/// @param current The switch to the device.
/// @param stage The stage that made it, which starts the message.
/// @throws std::runtime_error When the device could not be made current.
inline void start_on(const CurrentDevice& current, const char* stage) {
  if (!current.ok()) check(cudaGetLastError(), stage, "use the device");
  static_cast<void>(cudaGetLastError());
}

/// @brief Copy an image to device memory.
/// @tparam T The element type.
/// @param image The image.
/// @param rows Its rows.
/// @param cols Its columns.
/// @param target The device memory, `rows` times `pitch` bytes.
/// @param pitch The distance between two rows there in bytes.
/// @param stage The stage that asks, which starts the message.
/// @throws std::runtime_error When the copy fails.
template <class T>
void upload_image(const HostImage<T>& image, int rows, int cols, void* target, std::size_t pitch, const char* stage) {
  check(cudaMemcpy2D(target, pitch, image.data, image.step, static_cast<std::size_t>(cols) * sizeof(T),
                     static_cast<std::size_t>(rows), cudaMemcpyHostToDevice),
        stage, "upload an image");
}

/// @brief Copy bytes to device memory.
/// @param source The host memory.
/// @param bytes How many.
/// @param target The device memory.
/// @param stage The stage that asks, which starts the message.
/// @param stream The stream; on the default one the call returns when the copy is done, else the source has to stay
/// unchanged until the stream reached it.
/// @throws std::runtime_error When the copy fails.
inline void upload(
    const void* source, std::size_t bytes, void* target, const char* stage, StreamHandle stream = nullptr) {
  const cudaError_t status = stream == nullptr ? cudaMemcpy(target, source, bytes, cudaMemcpyHostToDevice)
                                               : cudaMemcpyAsync(target, source, bytes, cudaMemcpyHostToDevice, stream);
  check(status, stage, "upload the lines");
}

}  // namespace detail
}  // namespace lsfm
