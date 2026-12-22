//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lbd_kernel.cu
/// @brief The band sums of the LBD descriptor of FeatureDescriptorLBD.hpp, adapted from Lilian Zhang's work.
///
/// The sums repeat `FdcLBD<float>` operation by operation, so they are equal to the last bit: a row is summed by one
/// thread from its first sample to its last, a band by one thread over its rows in order, and the coordinates advance
/// by the same repeated additions. nvcc would fuse `a * b + c` into one rounding; the functions `__fmul_rn`,
/// `__fadd_rn` and `__fsub_rn` are never fused.

#include "current_device.cuh"
#include "device_block.cuh"
#include "lbd_kernel.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <memory_resource>
#include <stdexcept>
#include <string>
#include <vector>

namespace lsfm {
namespace detail {
namespace {

constexpr const char* kStage = "LBD descriptor";
constexpr int kThreadsPerBlock = 64;
constexpr int kSumsPerBand = 8;

// The regions of one launch have at most this many rows (16 MB of row sums) and samples, unless one alone has more.
// The second bound keeps a launch of lines as long as an image well below the two seconds after which Windows resets a
// card that drives a display; one thread samples a whole row, so a single line of millions of pixels can still exceed
// it.
constexpr std::int64_t kMaxRows = std::int64_t{1} << 20;
constexpr std::int64_t kMaxSamples = std::int64_t{1} << 28;

/// @brief A gradient on the device; both components have the same distance between two rows.
template <class T>
struct DeviceGradient {
  const char* dx = nullptr;
  const char* dy = nullptr;
  std::size_t step = 0;
  int rows = 0;
  int cols = 0;

  /// @brief The value of a component at the pixel nearest to a position, the image's border repeated outside it.
  __device__ float at(const char* component, float x, float y) const {
    const int col = min(max(static_cast<int>(roundf(x)), 0), cols - 1);
    const int row = min(max(static_cast<int>(roundf(y)), 0), rows - 1);
    return static_cast<float>(reinterpret_cast<const T*>(component + static_cast<std::size_t>(row) * step)[col]);
  }
};

/// @brief The weighted sums of a row: the positive and the negative part of the gradient along the line and across it.
struct RowSums {
  float along_positive = 0.0F;
  float along_negative = 0.0F;
  float across_positive = 0.0F;
  float across_negative = 0.0F;
};

__device__ std::size_t thread_index() { return static_cast<std::size_t>(blockIdx.x) * blockDim.x + threadIdx.x; }

/// @brief One thread per row of a region.
template <class T>
__global__ void sum_rows(DeviceGradient<T> gradient,
                         const LbdRegion* regions,
                         std::size_t count,
                         int rows,
                         const float* row_weights,
                         RowSums* sums) {
  const std::size_t index = thread_index();
  if (index >= count * static_cast<std::size_t>(rows)) return;
  const LbdRegion region = regions[index / rows];
  const int row = static_cast<int>(index % rows);

  float x = region.x;
  float y = region.y;
  for (int i = 0; i < row; ++i) {
    x = __fadd_rn(x, region.normal_x);
    y = __fadd_rn(y, region.normal_y);
  }

  RowSums sum;
  for (int i = 0; i < region.length; ++i) {
    const float dx = gradient.at(gradient.dx, x, y);
    const float dy = gradient.at(gradient.dy, x, y);
    const float along = __fsub_rn(__fmul_rn(region.normal_y, dx), __fmul_rn(region.normal_x, dy));
    const float across = __fadd_rn(__fmul_rn(region.normal_x, dx), __fmul_rn(region.normal_y, dy));
    if (along > 0) {
      sum.along_positive = __fadd_rn(sum.along_positive, along);
    } else {
      sum.along_negative = __fsub_rn(sum.along_negative, along);
    }
    if (across > 0) {
      sum.across_positive = __fadd_rn(sum.across_positive, across);
    } else {
      sum.across_negative = __fsub_rn(sum.across_negative, across);
    }
    x = __fadd_rn(x, region.normal_y);
    y = __fsub_rn(y, region.normal_x);
  }

  const float weight = row_weights[row];
  sums[index] = {__fmul_rn(weight, sum.along_positive), __fmul_rn(weight, sum.along_negative),
                 __fmul_rn(weight, sum.across_positive), __fmul_rn(weight, sum.across_negative)};
}

/// @brief Add a weighted row sum to a band's sum and its square to the band's sum of squares.
__device__ void add_row(float weight, float row_sum, float& sum, float& squares) {
  sum = __fadd_rn(sum, __fmul_rn(weight, row_sum));
  squares = __fadd_rn(squares, __fmul_rn(__fmul_rn(weight, weight), __fmul_rn(row_sum, row_sum)));
}

/// @brief One thread per band of a region, which sums the rows of the band before it, its own and those of the band
/// after it.
__global__ void sum_bands(
    const RowSums* row_sums, std::size_t count, int bands, int band_width, const float* local_weights, float* sums) {
  const std::size_t index = thread_index();
  if (index >= count * static_cast<std::size_t>(bands)) return;
  const std::size_t region = index / bands;
  const int band = static_cast<int>(index % bands);
  const int rows = bands * band_width;
  const RowSums* const of_region = row_sums + region * rows;

  float band_sums[kSumsPerBand] = {};
  const int first = (band - 1) * band_width;
  for (int row = max(first, 0); row < min(first + 3 * band_width, rows); ++row) {
    const float weight = local_weights[row - first];
    const RowSums& sum = of_region[row];
    add_row(weight, sum.along_positive, band_sums[0], band_sums[2]);
    add_row(weight, sum.along_negative, band_sums[1], band_sums[3]);
    add_row(weight, sum.across_positive, band_sums[4], band_sums[6]);
    add_row(weight, sum.across_negative, band_sums[5], band_sums[7]);
  }
  float* const out = sums + region * kSumsPerBand * bands + band;
  for (int k = 0; k < kSumsPerBand; ++k) out[k * bands] = band_sums[k];
}

/// @brief The blocks that hold a number of threads.
dim3 blocks_for(std::size_t threads) {
  return dim3(static_cast<unsigned int>((threads + kThreadsPerBlock - 1) / kThreadsPerBlock));
}

/// @brief The end of the regions one launch takes, from `first` on.
std::size_t batch_end(const std::vector<LbdRegion>& regions, std::size_t first, int rows) {
  std::int64_t batch_rows = 0;
  std::int64_t batch_samples = 0;
  std::size_t end = first;
  while (end != regions.size()) {
    batch_rows += rows;
    batch_samples += static_cast<std::int64_t>(rows) * regions[end].length;
    if (end != first && (batch_rows > kMaxRows || batch_samples > kMaxSamples)) break;
    ++end;
  }
  return end;
}

template <class T>
void upload_image(const HostImage<T>& image, int rows, int cols, void* target, std::size_t pitch) {
  check(cudaMemcpy2D(target, pitch, image.data, image.step, static_cast<std::size_t>(cols) * sizeof(T),
                     static_cast<std::size_t>(rows), cudaMemcpyHostToDevice),
        kStage, "upload the gradient");
}

void upload(const void* source, std::size_t bytes, void* target) {
  check(cudaMemcpy(target, source, bytes, cudaMemcpyHostToDevice), kStage, "upload the regions");
}

}  // namespace

template <class T>
void lbd_band_sums_on_device(const HostGradient<T>& gradient,
                             const std::vector<LbdRegion>& regions,
                             const LbdWeights& weights,
                             std::pmr::memory_resource& memory,
                             int device,
                             float* sums) {
  const int devices = runtime_device_count();
  if (device < 0 || device >= devices) {
    throw std::out_of_range(std::string(kStage) + ": no CUDA device " + std::to_string(device) + ", the machine has " +
                            std::to_string(devices));
  }
  const CurrentDevice current(device);
  if (!current.ok()) check(cudaGetLastError(), kStage, "use the device");
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());

  const std::size_t pitch = aligned_pitch(static_cast<std::size_t>(gradient.cols) * sizeof(T));
  const std::size_t image_bytes = pitch * static_cast<std::size_t>(gradient.rows);
  const DeviceBlock dx(memory, image_bytes);
  const DeviceBlock dy(memory, image_bytes);
  upload_image(gradient.dx, gradient.rows, gradient.cols, dx.as<void>(), pitch);
  upload_image(gradient.dy, gradient.rows, gradient.cols, dy.as<void>(), pitch);
  const DeviceGradient<T> on_device{dx.as<char>(), dy.as<char>(), pitch, gradient.rows, gradient.cols};

  const int rows = weights.bands * weights.band_width;
  const std::size_t local_count = 3 * static_cast<std::size_t>(weights.band_width);
  const DeviceBlock local_weights(memory, local_count * sizeof(float));
  const DeviceBlock row_weights(memory, static_cast<std::size_t>(rows) * sizeof(float));
  upload(weights.local, local_count * sizeof(float), local_weights.as<void>());
  upload(weights.rows, static_cast<std::size_t>(rows) * sizeof(float), row_weights.as<void>());

  const std::size_t sums_per_region = static_cast<std::size_t>(kSumsPerBand) * static_cast<std::size_t>(weights.bands);
  for (std::size_t first = 0; first != regions.size();) {
    const std::size_t end = batch_end(regions, first, rows);
    const std::size_t count = end - first;
    const DeviceBlock batch(memory, count * sizeof(LbdRegion));
    const DeviceBlock row_sums(memory, count * static_cast<std::size_t>(rows) * sizeof(RowSums));
    const DeviceBlock band_sums(memory, count * sums_per_region * sizeof(float));
    upload(regions.data() + first, count * sizeof(LbdRegion), batch.as<void>());

    sum_rows<T><<<blocks_for(count * static_cast<std::size_t>(rows)), kThreadsPerBlock>>>(
        on_device, batch.as<LbdRegion>(), count, rows, row_weights.as<float>(), row_sums.as<RowSums>());
    check(cudaGetLastError(), kStage, "launch the row kernel");
    sum_bands<<<blocks_for(count * static_cast<std::size_t>(weights.bands)), kThreadsPerBlock>>>(
        row_sums.as<RowSums>(), count, weights.bands, weights.band_width, local_weights.as<float>(),
        band_sums.as<float>());
    check(cudaGetLastError(), kStage, "launch the band kernel");
    check(cudaMemcpy(sums + first * sums_per_region, band_sums.as<void>(), count * sums_per_region * sizeof(float),
                     cudaMemcpyDeviceToHost),
          kStage, "download the band sums");
    first = end;
  }
}

template void lbd_band_sums_on_device<short>(const HostGradient<short>&,
                                             const std::vector<LbdRegion>&,
                                             const LbdWeights&,
                                             std::pmr::memory_resource&,
                                             int,
                                             float*);
template void lbd_band_sums_on_device<float>(const HostGradient<float>&,
                                             const std::vector<LbdRegion>&,
                                             const LbdWeights&,
                                             std::pmr::memory_resource&,
                                             int,
                                             float*);

}  // namespace detail
}  // namespace lsfm
