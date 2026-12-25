//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file pair_words.hpp
/// @brief How the bits for the pairs of a line filter lie in words, for the host and the kernels.

#pragma once

#include <cstddef>

namespace lsfm {
namespace detail {

constexpr int kPairWordBits = 64;  ///< @brief The pairs a word holds a bit for each of

/// @brief The words of a line of the first set: a bit for each line of the second.
/// @param second_count The lines of the second set.
/// @return The number of words.
constexpr std::size_t words_per_line(std::size_t second_count) {
  return (second_count + kPairWordBits - 1) / kPairWordBits;
}

}  // namespace detail
}  // namespace lsfm
