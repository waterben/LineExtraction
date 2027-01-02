//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file stream_handle.hpp
/// @brief How the interfaces of the kernels name a CUDA stream without a CUDA header.

#pragma once

/// @brief What `cudaStream_t` points to; `cuda_runtime.h` declares the same type.
struct CUstream_st;

namespace lsfm {
namespace detail {

/// @brief A `cudaStream_t`; null is the default stream.
using StreamHandle = ::CUstream_st*;

}  // namespace detail
}  // namespace lsfm
