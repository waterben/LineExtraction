/// @file test_lbd_bands.cpp
/// @brief Tests of the region, the weights and the last step of the LBD descriptor against values worked out by hand.

#include <geometry/line.hpp>
#include <lfd/detail/lbd_bands.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace {

using Bands = lsfm::detail::LbdBands<float>;

// The positions of the eight quantities in the sums, each with one value per band.
constexpr std::size_t kAlongPositive = 0;
constexpr std::size_t kAlongNegative = 1;
constexpr std::size_t kAlongPositiveSquares = 2;
constexpr std::size_t kAlongNegativeSquares = 3;
constexpr std::size_t kAcrossPositive = 4;
constexpr std::size_t kAcrossNegative = 5;
constexpr std::size_t kAcrossPositiveSquares = 6;
constexpr std::size_t kAcrossNegativeSquares = 7;

std::vector<float> descriptor_of(const Bands& bands, const std::vector<float>& sums) {
  std::vector<float> values(static_cast<std::size_t>(bands.size()));
  bands.descriptor(sums.data(), values.data());
  return values;
}

void expect_near(const std::vector<float>& actual, const std::vector<float>& expected) {
  ASSERT_EQ(actual.size(), expected.size());
  for (std::size_t i = 0; i != actual.size(); ++i) EXPECT_NEAR(actual[i], expected[i], 1e-6) << "value " << i;
}

TEST(LbdBands, SizesFollowTheBandsAndTheirWidth) {
  const Bands bands(9, 7);
  EXPECT_EQ(bands.bands(), 9);
  EXPECT_EQ(bands.band_width(), 7);
  EXPECT_EQ(bands.rows(), 63);
  EXPECT_EQ(bands.size(), 72);
}

TEST(LbdBands, WeightsAreGaussiansOverTheRows) {
  // Three rows around 1.5 with sigma 1.5, and two rows around 1 with sigma 1.
  const Bands bands(2, 1);
  expect_near(bands.local_weights(), {std::exp(-0.5F), std::exp(-0.25F / 4.5F), std::exp(-0.25F / 4.5F)});
  expect_near(bands.global_weights(), {std::exp(-0.5F), 1.0F});
}

TEST(LbdBands, TheFirstSampleIsACornerOfTheRegion) {
  const Bands bands(9, 7);
  const lsfm::LineSegment2f horizontal(lsfm::Vec4f(10.0F, 20.0F, 20.0F, 20.0F));
  const lsfm::Vec2f first = bands.first_sample(horizontal, 10);
  // Ten samples around x = 15 and 63 rows around y = 20.
  EXPECT_FLOAT_EQ(first.x(), 10.5F);
  EXPECT_FLOAT_EQ(first.y(), -11.0F);
}

TEST(LbdBands, MeansAndDeviationsAreNormalizedApartAndClipped) {
  // One band of one row, which divides by two: the means are 3 and 4, and squares of 36 and 64 give the deviations
  // sqrt(18 - 9) = 3 and sqrt(32 - 16) = 4. Both pairs become 0.6 and 0.8, are clipped to 0.4 and end as 0.5.
  const Bands bands(1, 1);
  std::vector<float> sums(8, 0.0F);
  sums[kAlongPositive] = 6.0F;
  sums[kAlongNegative] = 8.0F;
  sums[kAlongPositiveSquares] = 36.0F;
  sums[kAlongNegativeSquares] = 64.0F;
  expect_near(descriptor_of(bands, sums), {0.5F, 0.5F, 0.0F, 0.0F, 0.5F, 0.5F, 0.0F, 0.0F});
}

TEST(LbdBands, InnerBandsSumThreeBandsOfRowsAndOuterOnesTwo) {
  // Three bands of two rows: the outer sums are divided by 4 and the inner one by 6, so every mean is 1.
  const Bands bands(3, 2);
  std::vector<float> sums(24, 0.0F);
  for (const std::size_t quantity : {kAlongPositive, kAlongNegative, kAcrossPositive, kAcrossNegative}) {
    sums[quantity * 3] = 4.0F;
    sums[quantity * 3 + 1] = 6.0F;
    sums[quantity * 3 + 2] = 4.0F;
  }
  // Without squares the deviation's root is of a negative number, which counts as 0.
  const float mean = 1.0F / std::sqrt(12.0F);
  std::vector<float> expected;
  for (int band = 0; band != 3; ++band) {
    expected.insert(expected.end(), {mean, mean, mean, mean, 0.0F, 0.0F, 0.0F, 0.0F});
  }
  expect_near(descriptor_of(bands, sums), expected);
}

TEST(LbdBands, EachQuantityHasItsPlaceInTheBand) {
  const Bands bands(2, 1);
  const std::vector<std::pair<std::size_t, std::size_t>> quantities{{kAlongPositive, kAlongPositiveSquares},
                                                                    {kAlongNegative, kAlongNegativeSquares},
                                                                    {kAcrossPositive, kAcrossPositiveSquares},
                                                                    {kAcrossNegative, kAcrossNegativeSquares}};
  for (std::size_t place = 0; place != quantities.size(); ++place) {
    SCOPED_TRACE(place);
    const auto& [sum, squares] = quantities[place];
    // One value alone in its group ends as 1 after the normalization, whatever its size.
    std::vector<float> sums(16, 0.0F);
    sums[sum * 2 + 1] = 2.0F;
    std::vector<float> expected(16, 0.0F);
    expected[8 + place] = 1.0F;
    expect_near(descriptor_of(bands, sums), expected);

    // The mean of 1 and the deviation sqrt(4 - 1) are clipped alike.
    sums[squares * 2 + 1] = 8.0F;
    expected[8 + place] = std::sqrt(0.5F);
    expected[8 + place + 4] = std::sqrt(0.5F);
    expect_near(descriptor_of(bands, sums), expected);
  }
}

TEST(LbdBands, ARegionWithoutAGradientIsNotANumber) {
  for (const float value : descriptor_of(Bands(2, 1), std::vector<float>(16, 0.0F))) EXPECT_TRUE(std::isnan(value));
}

}  // namespace
