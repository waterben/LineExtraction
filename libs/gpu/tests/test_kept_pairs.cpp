/// @file test_kept_pairs.cpp
/// @brief Tests of the list the host makes of the bits of a line filter

#include <gpu/detail/kept_pairs.hpp>
#include <gpu/detail/pair_words.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::LinePairs;
using lsfm::detail::kPairWordBits;
using lsfm::detail::words_per_line;
using lsfm::detail::write_kept_pairs;
using Pairs = std::vector<std::pair<int, int>>;

Pairs indices(const LinePairs& list) {
  Pairs pairs;
  for (const auto& match : list) pairs.emplace_back(match.queryIdx, match.matchIdx);
  return pairs;
}

/// @brief The words of `lines` lines, each of whose bits is set with a chance of one in `rarity`.
std::vector<std::uint64_t> random_words(std::size_t lines, std::size_t second_count, int rarity, std::uint64_t seed) {
  const std::size_t row_words = words_per_line(second_count);
  std::vector<std::uint64_t> words(lines * row_words, 0);
  cv::RNG rng(seed);
  for (std::size_t line = 0; line != lines; ++line) {
    for (std::size_t second = 0; second != second_count; ++second) {
      if (rng.uniform(0, rarity) == 0) {
        words[line * row_words + second / kPairWordBits] |= std::uint64_t{1} << (second % kPairWordBits);
      }
    }
  }
  return words;
}

/// @brief The pairs of the words, bit by bit.
Pairs expected_pairs(const std::vector<std::uint64_t>& words, std::size_t row_words, int first_line) {
  Pairs pairs;
  for (std::size_t bit = 0; bit != words.size() * kPairWordBits; ++bit) {
    if ((words[bit / kPairWordBits] >> (bit % kPairWordBits) & 1U) == 0) continue;
    const std::size_t row_bits = row_words * kPairWordBits;
    pairs.emplace_back(first_line + static_cast<int>(bit / row_bits), static_cast<int>(bit % row_bits));
  }
  return pairs;
}

TEST(KeptPairs, AreThoseOfTheBitsInOrder) {
  // One line, one word, and more words than one thread takes.
  for (const auto& [lines, second_count] :
       std::vector<std::pair<std::size_t, std::size_t>>{{1, 1}, {3, 64}, {5, 65}, {600, 5000}, {2, 1200000}}) {
    SCOPED_TRACE(std::to_string(lines) + " x " + std::to_string(second_count));
    const std::size_t row_words = words_per_line(second_count);
    const std::vector<std::uint64_t> words = random_words(lines, second_count, second_count < 100 ? 2 : 50, 3);
    LinePairs pairs;
    const std::size_t end = write_kept_pairs(words.data(), lines, row_words, 7, 0, pairs);
    EXPECT_EQ(end, pairs.size());
    EXPECT_EQ(indices(pairs), expected_pairs(words, row_words, 7));
  }
}

TEST(KeptPairs, FollowThePairsOfEarlierLinesAndReplaceWhatIsBehindThem) {
  constexpr std::size_t kSecond = 300;
  const std::size_t row_words = words_per_line(kSecond);
  const std::vector<std::uint64_t> first = random_words(40, kSecond, 9, 1);
  const std::vector<std::uint64_t> second = random_words(30, kSecond, 9, 2);
  Pairs expected = expected_pairs(first, row_words, 0);
  const Pairs behind = expected_pairs(second, row_words, 40);
  expected.insert(expected.end(), behind.begin(), behind.end());

  // Longer than the result, shorter than its first part, and empty. The old pairs have a distance.
  for (const std::size_t old : {std::size_t{5000}, std::size_t{10}, std::size_t{0}}) {
    SCOPED_TRACE(old);
    LinePairs pairs(old, LinePairs::value_type(-5, -5, 1.0F));
    std::size_t end = write_kept_pairs(first.data(), 40, row_words, 0, 0, pairs);
    end = write_kept_pairs(second.data(), 30, row_words, 40, end, pairs);
    ASSERT_LE(end, pairs.size());
    pairs.resize(end);
    EXPECT_EQ(indices(pairs), expected);
    for (const auto& pair : pairs) EXPECT_EQ(pair.distance, LinePairs::value_type().distance);
  }
}

TEST(KeptPairs, NoBitGivesNoPair) {
  const std::vector<std::uint64_t> words(200, 0);
  LinePairs pairs;
  EXPECT_EQ(write_kept_pairs(words.data(), 100, 2, 0, 0, pairs), 0U);
  EXPECT_TRUE(pairs.empty());
  EXPECT_EQ(write_kept_pairs(words.data(), 0, 2, 0, 0, pairs), 0U);
}

}  // namespace
