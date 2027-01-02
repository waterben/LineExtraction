//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_matches.hpp
/// @brief How the switched line matchers rank the candidates of a line, compiled for the host and for a device.
///
/// Internal to `lib_gpu`, and in an include directory so that its tests reach it without a device.

#pragma once

#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

/// @brief Marks a function that nvcc compiles for the host and for a device.
#if defined(__CUDACC__)
#  define LSFM_LINE_MATCHES_FUNCTION __host__ __device__ inline
#else
#  define LSFM_LINE_MATCHES_FUNCTION inline
#endif

namespace lsfm {
namespace detail {

constexpr int kLrSideValues = 20;                       ///< @brief The values of one side of a left-right descriptor
constexpr int kLrDescriptorValues = 2 * kLrSideValues;  ///< @brief The values of a left-right descriptor

/// @brief The distance of one side of two descriptors.
///
/// The square of a `float` is exact in `double`, so it does not matter whether a compiler fuses it with the sum.
/// @param a The side of one descriptor
/// @param b The same side of the other
/// @return Their Euclidean distance
LSFM_LINE_MATCHES_FUNCTION float side_distance(const float* a, const float* b) {
  double sum = 0;
  for (int i = 0; i < kLrSideValues; ++i) {
    const float difference = a[i] - b[i];
    sum += static_cast<double>(difference) * static_cast<double>(difference);
  }
  return static_cast<float>(sqrt(sum));
}

/// @brief The distance of two left-right descriptors, as `LRDescritpor::distance` defines it: the product of the
/// distances of their sides.
/// @param a A descriptor of `kLrDescriptorValues` values
/// @param b Another one
/// @return The distance, 0 or more, or not a number where a value is not
LSFM_LINE_MATCHES_FUNCTION float lr_distance(const float* a, const float* b) {
  return side_distance(a, b) * side_distance(a + kLrSideValues, b + kLrSideValues);
}

/// @brief A candidate of a line as one number: the smaller number is the nearer candidate, or of two at the same
/// distance the one with the smaller index.
using CandidateKey = unsigned long long;

static_assert(sizeof(CandidateKey) == 8 && sizeof(float) == 4);

/// @brief The key of a line without a candidate, larger than any other.
constexpr CandidateKey kNoCandidate = ~CandidateKey{0};

/// @brief Whether a distance can be ranked: any but one that is not a number.
/// @param distance The distance
/// @return True when it can
LSFM_LINE_MATCHES_FUNCTION bool is_ranked(float distance) { return distance >= 0.0F; }

/// @brief The key of a candidate.
/// @param distance Its distance, 0 or more; the bits of such a `float` have its order
/// @param index Its index, 0 or more
/// @return The key
LSFM_LINE_MATCHES_FUNCTION CandidateKey candidate_key(float distance, int index) {
  std::uint32_t bits = 0;
  memcpy(&bits, &distance, sizeof(bits));
  return (static_cast<CandidateKey>(bits) << 32U) | static_cast<std::uint32_t>(index);
}

/// @brief The distance of a candidate.
/// @param key Its key, not `kNoCandidate`
/// @return The distance `candidate_key` was given
LSFM_LINE_MATCHES_FUNCTION float key_distance(CandidateKey key) {
  const auto bits = static_cast<std::uint32_t>(key >> 32U);
  float distance = 0;
  memcpy(&distance, &bits, sizeof(distance));
  return distance;
}

/// @brief The index of a candidate.
/// @param key Its key, not `kNoCandidate`
/// @return The index `candidate_key` was given
LSFM_LINE_MATCHES_FUNCTION int key_index(CandidateKey key) { return static_cast<int>(static_cast<std::uint32_t>(key)); }

/// @brief The nearest candidate of every line of two sets.
struct NearestCandidates {
  std::vector<CandidateKey> of_first{};   ///< @brief Per line of the first set, the key of its nearest of the second
  std::vector<CandidateKey> of_second{};  ///< @brief The same for the second set
};

}  // namespace detail
}  // namespace lsfm
