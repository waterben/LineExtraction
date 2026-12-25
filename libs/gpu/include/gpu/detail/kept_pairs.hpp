//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file kept_pairs.hpp
/// @brief The bits a device writes for the pairs of a line filter, and how the host lists the pairs they stand for.

#pragma once

#include <gpu/detail/pair_words.hpp>
#include <gpu/line_filter.hpp>

#include <cstddef>
#include <cstdint>

namespace lsfm {
namespace detail {

/// @brief Write the pairs some lines of the first set are kept in to a list, on the threads OpenCV has.
///
/// The list is not emptied first: a pair written over an old one costs less than one in new memory.
/// @param words `row_words` words per line. Bit b of a line's word w is set where the line is kept with line 64 w + b
/// of the second set.
/// @param lines The number of lines.
/// @param row_words The words of a line, at least one.
/// @param first_line The number of the first of the lines in the first set.
/// @param begin Where in the list the pairs start; what is behind it is written over.
/// @param pairs The list, which grows where it is too short. The pairs come sorted by the first and then by the
/// second line.
/// @return The place behind the last pair.
std::size_t write_kept_pairs(const std::uint64_t* words,
                             std::size_t lines,
                             std::size_t row_words,
                             int first_line,
                             std::size_t begin,
                             LinePairs& pairs);

}  // namespace detail
}  // namespace lsfm
