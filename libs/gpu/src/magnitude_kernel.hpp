//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file magnitude_kernel.hpp
/// @brief The CUDA kernels that make a magnitude image and reduce it, behind an interface that names no CUDA type.

#pragma once

#include "device_image.hpp"
#include "stream_handle.hpp"

namespace lsfm {
namespace detail {

/// @brief The most bins `count_magnitudes` takes: they lie in a block's shared memory.
constexpr int kMaxDeviceBins = 4096;

/// @brief Compute the squared magnitude of two derivatives on the current device and its default stream.
/// @param gx The x derivative.
/// @param gy The y derivative.
/// @param rows The rows of every image.
/// @param cols The columns of every image.
/// @param magnitude Receives `gx * gx + gy * gy`.
/// @throws std::runtime_error When a CUDA call fails.
void square_magnitude(DeviceImage<const short> gx,
                      DeviceImage<const short> gy,
                      int rows,
                      int cols,
                      DeviceImage<int> magnitude,
                      StreamHandle stream = nullptr);

/// @brief Count magnitudes into bins on the current device and its default stream, as `ThresholdOtsu` does.
///
/// A magnitude `m` falls into bin `(m - lower) * scale`, rounded down; one below the bins counts for the first and
/// one above them for the last.
/// @tparam FT The type the product is computed in: `float` or `double`.
/// @param magnitude The image; no value is negative.
/// @param rows Its rows.
/// @param cols Its columns.
/// @param lower The magnitude at which the first bin begins.
/// @param scale The bins per unit of magnitude, positive and finite.
/// @param bin_count The number of bins, at most `kMaxDeviceBins`.
/// @param bins The counts in device memory; the caller sets them to 0.
/// @param tops The largest magnitude of each bin in device memory; the caller sets them to 0.
/// @throws std::runtime_error When a CUDA call fails.
template <class FT>
void count_magnitudes(
    DeviceImage<const int> magnitude, int rows, int cols, FT lower, FT scale, int bin_count, int* bins, int* tops);

/// @brief Find the largest magnitude inside a border on the current device and its default stream.
/// @param magnitude The image.
/// @param rows Its rows.
/// @param cols Its columns.
/// @param border The width of the frame that is left out.
/// @param max One value in device memory, which the caller sets to 0; it receives the maximum, at least 0.
/// @throws std::runtime_error When a CUDA call fails.
void find_magnitude_max(DeviceImage<const int> magnitude, int rows, int cols, int border, int* max);

}  // namespace detail
}  // namespace lsfm
