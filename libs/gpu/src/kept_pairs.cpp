//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/detail/kept_pairs.hpp>
#include <gpu/detail/pair_words.hpp>
#include <opencv2/core.hpp>

#include <algorithm>
#include <bit>
#include <functional>
#include <numeric>
#include <vector>

namespace lsfm {
namespace detail {

namespace {

/// @brief The fewest words a thread is started for.
constexpr std::size_t kStripeWords = std::size_t{1} << 14;

}  // namespace

std::size_t write_kept_pairs(const std::uint64_t* words,
                             std::size_t lines,
                             std::size_t row_words,
                             int first_line,
                             std::size_t begin,
                             LinePairs& pairs) {
  const std::size_t stripe_lines = std::max<std::size_t>(kStripeWords / row_words, 1);
  const std::size_t stripes = (lines + stripe_lines - 1) / stripe_lines;
  const auto for_each_stripe = [&](const auto& body) {
    cv::parallel_for_(cv::Range(0, static_cast<int>(stripes)), [&](const cv::Range& range) {
      for (int i = range.start; i < range.end; ++i) {
        const auto stripe = static_cast<std::size_t>(i);
        body(stripe, stripe * stripe_lines, std::min((stripe + 1) * stripe_lines, lines));
      }
    });
  };

  // Where each stripe writes, and behind the last one the end.
  std::vector<std::size_t> places(stripes + 1, 0);
  places[0] = begin;
  for_each_stripe([&](std::size_t stripe, std::size_t first, std::size_t last) {
    places[stripe + 1] =
        std::transform_reduce(words + first * row_words, words + last * row_words, std::size_t{0}, std::plus<>(),
                              [](std::uint64_t word) { return static_cast<std::size_t>(std::popcount(word)); });
  });
  std::partial_sum(places.begin(), places.end(), places.begin());
  if (places.back() > pairs.size()) pairs.resize(places.back());

  for_each_stripe([&](std::size_t stripe, std::size_t first, std::size_t last) {
    auto* pair = pairs.data() + places[stripe];
    const std::uint64_t* word = words + first * row_words;
    for (std::size_t line = first; line != last; ++line) {
      for (std::size_t w = 0; w != row_words; ++w) {
        for (std::uint64_t bits = *word++; bits != 0; bits &= bits - 1) {
          *pair++ = LinePairs::value_type(first_line + static_cast<int>(line),
                                          static_cast<int>(w) * kPairWordBits + std::countr_zero(bits));
        }
      }
    }
  });
  return places.back();
}

}  // namespace detail
}  // namespace lsfm
