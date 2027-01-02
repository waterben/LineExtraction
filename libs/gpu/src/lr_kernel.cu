//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file lr_kernel.cu
/// @brief The row sums of the left-right descriptor of GenericDescriptor.hpp.
///
/// The sums repeat `GchGradImgInterpolate<float>` operation by operation, so they are equal to the last bit: one thread
/// walks a row from its first position to its last by the same repeated additions. nvcc would fuse `a * b + c` into one
/// rounding; the functions `__fmul_rn`, `__fadd_rn` and `__fsub_rn` are never fused.

#include "current_device.cuh"
#include "device_block.cuh"
#include "kernel_support.cuh"
#include "lr_kernel.hpp"

#include <cstddef>
#include <cuda_runtime.h>
#include <memory_resource>
#include <vector>

namespace lsfm {
namespace detail {
namespace {

constexpr const char* kStage = "left-right descriptor";
constexpr std::size_t kSumsPerRegion = static_cast<std::size_t>(kLrRows) * kLrSumsPerRow;

/// @brief An image on the device.
template <class T>
struct DeviceImage {
  const char* data = nullptr;
  std::size_t pitch = 0;

  __device__ float at(int row, int col) const {
    return static_cast<float>(reinterpret_cast<const T*>(data + static_cast<std::size_t>(row) * pitch)[col]);
  }
};

/// @brief The images on the device, all of one size.
template <class G, class I>
struct DeviceImages {
  DeviceImage<G> gx{};
  DeviceImage<G> gy{};
  DeviceImage<I> img{};
  int rows = 0;
  int cols = 0;
};

/// @brief The pixel nearest to a coordinate as `FastRoundNearestInterpolator` finds it, which adds in `double` and
/// rounds down; the image's border is repeated outside it.
__device__ int nearest(float coordinate, int size) {
  return min(max(static_cast<int>(floor(static_cast<double>(coordinate) + 0.5)), 0), size - 1);
}

/// @brief Add a value to the sum of its sign and its square to that sum's squares, five places further.
__device__ void add_signed(float value, float* sums) {
  const int part = value < 0 ? 1 : 0;
  sums[part] = part == 1 ? __fsub_rn(sums[1], value) : __fadd_rn(sums[0], value);
  sums[part + 5] = __fadd_rn(sums[part + 5], __fmul_rn(value, value));
}

/// @brief One thread per row of a region.
template <class G, class I>
__global__ void sum_rows(DeviceImages<G, I> images, const LrRegion* regions, std::size_t count, float* sums) {
  const std::size_t index = thread_index();
  if (index >= count * kLrRows) return;
  const LrRegion& region = regions[index / kLrRows];
  const float along_x = region.along_x;
  const float along_y = region.along_y;
  const float normal_x = region.normal_x;
  const float normal_y = region.normal_y;
  const int steps = region.steps;

  float x = region.x[index % kLrRows];
  float y = region.y[index % kLrRows];
  float sum[kLrSumsPerRow] = {};
  for (int i = 0; i < steps; ++i) {
    const int col = nearest(x, images.cols);
    const int row = nearest(y, images.rows);
    const float gx = images.gx.at(row, col);
    const float gy = images.gy.at(row, col);
    const float intensity = images.img.at(row, col);
    add_signed(__fsub_rn(__fmul_rn(normal_y, gx), __fmul_rn(normal_x, gy)), sum);
    add_signed(__fadd_rn(__fmul_rn(normal_x, gx), __fmul_rn(normal_y, gy)), sum + 2);
    sum[4] = __fadd_rn(sum[4], intensity);
    sum[9] = __fadd_rn(sum[9], __fmul_rn(intensity, intensity));
    x = __fadd_rn(x, along_x);
    y = __fadd_rn(y, along_y);
  }
  for (int k = 0; k < kLrSumsPerRow; ++k) sums[index * kLrSumsPerRow + k] = sum[k];
}

/// @brief One thread per row of a region makes the row's values from its sums, as `GradImgRows::values` does.
__global__ void write_values(const LrRegion* regions, const float* sums, std::size_t count, float* descriptors) {
  const std::size_t index = thread_index();
  if (index >= count * kLrRows) return;
  const float norm = regions[index / kLrRows].norm;
  const float* const row = sums + index * kLrSumsPerRow;
  float* const values = descriptors + index * kLrSumsPerRow;
  for (int k = 0; k < 5; ++k) {
    const float mean = __fmul_rn(row[k], norm);
    const float variance = __fsub_rn(__fmul_rn(row[k + 5], norm), __fmul_rn(mean, mean));
    // Not fmaxf, which drops a variance that is not a number.
    const float deviation = __fsqrt_rn(variance < 0.0F ? 0.0F : variance);
    values[k] = k == 4 ? mean * 2.0F : mean;
    values[k + 5] = k == 4 ? deviation * 2.0F : deviation;
  }
}

/// @brief Upload the images to the current device, sum them along the rows of the regions launch by launch, and hand
/// the sums of each launch on.
/// @tparam Use A function that takes the first region of a launch, their number, and their regions and sums in device
/// memory, which are given back when it returns.
template <class G, class I, class Use>
void sum_regions(const LrImages<G, I>& images,
                 const std::vector<LrRegion>& regions,
                 std::pmr::memory_resource& memory,
                 const Use& use) {
  const auto rows = static_cast<std::size_t>(images.rows);
  const std::size_t gradient_pitch = aligned_pitch(static_cast<std::size_t>(images.cols) * sizeof(G));
  const std::size_t image_pitch = aligned_pitch(static_cast<std::size_t>(images.cols) * sizeof(I));
  const DeviceBlock gx(memory, gradient_pitch * rows);
  const DeviceBlock gy(memory, gradient_pitch * rows);
  const DeviceBlock img(memory, image_pitch * rows);
  upload_image(images.gx, images.rows, images.cols, gx.as<void>(), gradient_pitch, kStage);
  upload_image(images.gy, images.rows, images.cols, gy.as<void>(), gradient_pitch, kStage);
  upload_image(images.img, images.rows, images.cols, img.as<void>(), image_pitch, kStage);
  const DeviceImages<G, I> on_device{{gx.as<char>(), gradient_pitch},
                                     {gy.as<char>(), gradient_pitch},
                                     {img.as<char>(), image_pitch},
                                     images.rows,
                                     images.cols};

  for (std::size_t first = 0; first != regions.size();) {
    const std::size_t end =
        launch_end(first, regions.size(), kLrRows, [&](std::size_t region) { return regions[region].steps; });
    const std::size_t count = end - first;
    const DeviceBlock batch(memory, count * sizeof(LrRegion));
    const DeviceBlock row_sums(memory, count * kSumsPerRegion * sizeof(float));
    upload(regions.data() + first, count * sizeof(LrRegion), batch.as<void>(), kStage);

    sum_rows<G, I><<<blocks_for(count * kLrRows), kThreadsPerBlock>>>(on_device, batch.as<LrRegion>(), count,
                                                                      row_sums.as<float>());
    check(cudaGetLastError(), kStage, "launch the row kernel");
    use(first, count, batch.as<LrRegion>(), row_sums.as<float>());
    first = end;
  }
}

}  // namespace

template <class G, class I>
void lr_row_sums_on_device(const LrImages<G, I>& images,
                           const std::vector<LrRegion>& regions,
                           std::pmr::memory_resource& memory,
                           int device,
                           float* sums) {
  require_device(device, kStage);
  const CurrentDevice current(device);
  start_on(current, kStage);
  sum_regions(images, regions, memory,
              [&](std::size_t first, std::size_t count, const LrRegion*, const float* row_sums) {
                check(cudaMemcpy(sums + first * kSumsPerRegion, row_sums, count * kSumsPerRegion * sizeof(float),
                                 cudaMemcpyDeviceToHost),
                      kStage, "download the row sums");
              });
}

template <class G, class I>
void lr_descriptors_to_device(const LrImages<G, I>& images,
                              const std::vector<LrRegion>& regions,
                              std::pmr::memory_resource& memory,
                              float* descriptors) {
  sum_regions(images, regions, memory,
              [&](std::size_t first, std::size_t count, const LrRegion* batch, const float* row_sums) {
                write_values<<<blocks_for(count * kLrRows), kThreadsPerBlock>>>(batch, row_sums, count,
                                                                                descriptors + first * kSumsPerRegion);
                check(cudaGetLastError(), kStage, "launch the kernel of the values");
              });
}

template void lr_row_sums_on_device<short, unsigned char>(
    const LrImages<short, unsigned char>&, const std::vector<LrRegion>&, std::pmr::memory_resource&, int, float*);
template void lr_row_sums_on_device<float, float>(
    const LrImages<float, float>&, const std::vector<LrRegion>&, std::pmr::memory_resource&, int, float*);
template void lr_descriptors_to_device<short, unsigned char>(const LrImages<short, unsigned char>&,
                                                             const std::vector<LrRegion>&,
                                                             std::pmr::memory_resource&,
                                                             float*);
template void lr_descriptors_to_device<float, float>(const LrImages<float, float>&,
                                                     const std::vector<LrRegion>&,
                                                     std::pmr::memory_resource&,
                                                     float*);

}  // namespace detail
}  // namespace lsfm
