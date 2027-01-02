//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
// The band sums in this file are adapted from LineDescriptor.cpp of Lilian Zhang's
// LBD code, in the version ported to OpenCV by Manuele Tamburrano and Stefano Fabri
// (https://github.com/mtamburrano/LBD_Descriptor), which is distributed under this license:
//
// Copyright (C) 2011-2012, Lilian Zhang, all rights reserved.
// Copyright (C) 2013, Manuele Tamburrano, Stefano Fabri, all rights reserved.
// Third party copyrights are property of their respective owners.
//
// Redistribution and use in source and binary forms, with or without modification,
// are permitted provided that the following conditions are met:
//
//   * Redistributions of source code must retain the above copyright notice,
//     this list of conditions and the following disclaimer.
//
//   * Redistributions in binary form must reproduce the above copyright notice,
//     this list of conditions and the following disclaimer in the documentation
//     and/or other materials provided with the distribution.
//
//   * The name of the copyright holders may not be used to endorse or promote products
//     derived from this software without specific prior written permission.
//
// This software is provided by the copyright holders and contributors "as is" and
// any express or implied warranties, including, but not limited to, the implied
// warranties of merchantability and fitness for a particular purpose are disclaimed.
// In no event shall the Intel Corporation or contributors be liable for any direct,
// indirect, incidental, special, exemplary, or consequential damages
// (including, but not limited to, procurement of substitute goods or services;
// loss of use, data, or profits; or business interruption) however caused
// and on any theory of liability, whether in contract, strict liability,
// or tort (including negligence or otherwise) arising in any way out of
// the use of this software, even if advised of the possibility of such damage.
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
#include "kernel_support.cuh"
#include "lbd_kernel.hpp"
#include "line_rules.hpp"

#include <cstddef>
#include <cstdint>
#include <cuda_runtime.h>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {
namespace {

constexpr const char* kStage = "LBD descriptor";
constexpr int kSumsPerBand = 8;

/// @brief A gradient on the device.
template <class T>
struct DeviceGradient {
  DeviceImage<const T> dx{};
  DeviceImage<const T> dy{};
  int rows = 0;
  int cols = 0;

  /// @brief The value of a component at the pixel nearest to a position, the image's border repeated outside it.
  __device__ float at(const DeviceImage<const T>& component, float x, float y) const {
    const int col = min(max(static_cast<int>(roundf(x)), 0), cols - 1);
    const int row = min(max(static_cast<int>(roundf(y)), 0), rows - 1);
    const char* const line =
        reinterpret_cast<const char*>(component.data) + static_cast<std::size_t>(row) * component.step;
    return static_cast<float>(reinterpret_cast<const T*>(line)[col]);
  }
};

/// @brief The weighted sums of a row: the positive and the negative part of the gradient along the line and across it.
struct RowSums {
  float along_positive = 0.0F;
  float along_negative = 0.0F;
  float across_positive = 0.0F;
  float across_negative = 0.0F;
};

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

/// @brief The region of a segment of the line chains, computed as `LbdBands::first_sample` does for the
/// `LineSegment<float>` between the segment's first and last point, with the same operations in the same order.
__device__ LbdRegion region_of(const FittedRange& segment, const ChainPoint& first, const ChainPoint& last, int rows) {
  LbdRegion region;
  if (!isfinite(segment.nx) || !isfinite(segment.ny)) return region;
  float nx = segment.nx;
  float ny = segment.ny;
  float distance = add(mul(nx, segment.cx), mul(ny, segment.cy));
  float begin = add(mul(ny, static_cast<float>(first.x)), -mul(nx, static_cast<float>(first.y)));
  float end = add(mul(ny, static_cast<float>(last.x)), -mul(nx, static_cast<float>(last.y)));
  if (begin > end) {
    nx = -nx;
    ny = -ny;
    distance = -distance;
    begin = -begin;
    end = -end;
  }
  const float length = add(end, -begin);
  const float center = add(begin, length / 2.0F);
  const float center_x = add(mul(distance, nx), mul(ny, center));
  const float center_y = add(mul(distance, ny), -mul(nx, center));

  region.normal_x = nx;
  region.normal_y = ny;
  region.length = static_cast<int>(length);
  const float along = -static_cast<float>(region.length - 1) / 2.0F;
  const float across = -static_cast<float>(rows - 1) / 2.0F;
  region.x = add(add(mul(ny, along), mul(nx, across)), center_x);
  region.y = add(add(mul(ny, across), -mul(nx, along)), center_y);
  return region;
}

/// @brief One thread per segment.
__global__ void find_regions(
    const ChainPoint* points, const FittedRange* segments, std::size_t count, int rows, LbdRegion* regions) {
  const std::size_t index = thread_index();
  if (index >= count) return;
  const FittedRange segment = segments[index];
  regions[index] = region_of(segment, points[segment.range.begin], points[segment.range.end - 1], rows);
}

/// @brief Sum the bands of regions in launches of a bounded size and download the sums.
/// @param gradient The gradient.
/// @param count The number of regions.
/// @param samples_of A function from a region's index to the most samples one of its rows has.
/// @param put_regions A function that writes the regions from a first one on, as many as asked for, to device memory.
/// @param weights The weights.
/// @param memory Device memory for the weights, the regions and the sums.
/// @param[out] sums Room for the sums of every region.
template <class T, class SamplesOf, class PutRegions>
void sum_in_launches(const DeviceGradient<T>& gradient,
                     std::size_t count,
                     SamplesOf samples_of,
                     PutRegions put_regions,
                     const LbdWeights& weights,
                     std::pmr::memory_resource& memory,
                     float* sums,
                     StreamHandle stream) {
  const int rows = weights.bands * weights.band_width;
  const std::size_t local_count = 3 * static_cast<std::size_t>(weights.band_width);
  const DeviceBlock local_weights(memory, local_count * sizeof(float));
  const DeviceBlock row_weights(memory, static_cast<std::size_t>(rows) * sizeof(float));
  upload(weights.local, local_count * sizeof(float), local_weights.as<void>(), kStage, stream);
  upload(weights.rows, static_cast<std::size_t>(rows) * sizeof(float), row_weights.as<void>(), kStage, stream);

  const std::size_t sums_per_region = static_cast<std::size_t>(kSumsPerBand) * static_cast<std::size_t>(weights.bands);
  for (std::size_t first = 0; first != count;) {
    const std::size_t end = launch_end(first, count, rows, samples_of);
    const std::size_t taken = end - first;
    const DeviceBlock regions(memory, taken * sizeof(LbdRegion));
    const DeviceBlock row_sums(memory, taken * static_cast<std::size_t>(rows) * sizeof(RowSums));
    const DeviceBlock band_sums(memory, taken * sums_per_region * sizeof(float));
    put_regions(first, taken, regions.as<LbdRegion>());

    sum_rows<T><<<blocks_for(taken * static_cast<std::size_t>(rows)), kThreadsPerBlock, 0, stream>>>(
        gradient, regions.as<LbdRegion>(), taken, rows, row_weights.as<float>(), row_sums.as<RowSums>());
    check(cudaGetLastError(), kStage, "launch the row kernel");
    sum_bands<<<blocks_for(taken * static_cast<std::size_t>(weights.bands)), kThreadsPerBlock, 0, stream>>>(
        row_sums.as<RowSums>(), taken, weights.bands, weights.band_width, local_weights.as<float>(),
        band_sums.as<float>());
    check(cudaGetLastError(), kStage, "launch the band kernel");
    float* const target = sums + first * sums_per_region;
    const std::size_t bytes = taken * sums_per_region * sizeof(float);
    // The download ends the launch's work on the stream, so the blocks can go back to the pool.
    if (stream == nullptr) {
      check(cudaMemcpy(target, band_sums.as<void>(), bytes, cudaMemcpyDeviceToHost), kStage, "download the band sums");
    } else {
      check(cudaMemcpyAsync(target, band_sums.as<void>(), bytes, cudaMemcpyDeviceToHost, stream), kStage,
            "download the band sums");
      check(cudaStreamSynchronize(stream), kStage, "wait for the band sums");
    }
    first = end;
  }
}

}  // namespace

template <class T>
void lbd_band_sums_on_device(const HostGradient<T>& gradient,
                             const std::vector<LbdRegion>& regions,
                             const LbdWeights& weights,
                             std::pmr::memory_resource& memory,
                             int device,
                             float* sums) {
  require_device(device, kStage);
  const CurrentDevice current(device);
  start_on(current, kStage);

  const std::size_t pitch = aligned_pitch(static_cast<std::size_t>(gradient.cols) * sizeof(T));
  const std::size_t image_bytes = pitch * static_cast<std::size_t>(gradient.rows);
  const DeviceBlock dx(memory, image_bytes);
  const DeviceBlock dy(memory, image_bytes);
  upload_image(gradient.dx, gradient.rows, gradient.cols, dx.as<void>(), pitch, kStage);
  upload_image(gradient.dy, gradient.rows, gradient.cols, dy.as<void>(), pitch, kStage);
  const DeviceGradient<T> on_device{{dx.as<T>(), pitch}, {dy.as<T>(), pitch}, gradient.rows, gradient.cols};

  sum_in_launches(
      on_device, regions.size(), [&](std::size_t region) { return regions[region].length; },
      [&](std::size_t first, std::size_t count, LbdRegion* target) {
        upload(regions.data() + first, count * sizeof(LbdRegion), target, kStage);
      },
      weights, memory, sums, nullptr);
}

void lbd_band_sums_of_chains(const ChainRegions& chains,
                             const std::vector<int>& pixels,
                             const LbdWeights& weights,
                             std::pmr::memory_resource& memory,
                             float* sums,
                             StreamHandle stream) {
  // An error an earlier, unrelated call left behind is not this one's.
  static_cast<void>(cudaGetLastError());
  const int rows = weights.bands * weights.band_width;
  const DeviceGradient<short> gradient{chains.dx, chains.dy, chains.rows, chains.cols};
  sum_in_launches(
      gradient, pixels.size(),
      // From one point to the next a chain advances by at most the diagonal of a pixel.
      [&](std::size_t segment) { return std::int64_t{3} * pixels[segment] / 2; },
      [&](std::size_t first, std::size_t count, LbdRegion* target) {
        find_regions<<<blocks_for(count), kThreadsPerBlock, 0, stream>>>(chains.points, chains.segments + first, count,
                                                                         rows, target);
        check(cudaGetLastError(), kStage, "launch the kernel that places the regions");
      },
      weights, memory, sums, stream);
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
