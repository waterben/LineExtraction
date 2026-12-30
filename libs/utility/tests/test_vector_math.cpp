//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_vector_math.cpp
/// @brief The loop math functions against the standard ones. Only a release build
///        (--config=release) vectorizes the loops here.

#include <utility/vector_math.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

namespace vmath = lsfm::vmath;

namespace {

// Special values first, then angles and coordinates of both signs. The number of values is
// a multiple of 8, so that a vectorized loop takes each of them in a vector.
template <class T>
std::vector<T> values() {
  const T inf = std::numeric_limits<T>::infinity();
  std::vector<T> v{T(0),
                   -T(0),
                   T(1),
                   -T(1),
                   inf,
                   -inf,
                   std::numeric_limits<T>::quiet_NaN(),
                   std::numeric_limits<T>::max(),
                   std::numeric_limits<T>::min()};
  for (int i = 0; v.size() != 256; ++i) v.push_back((i % 2 != 0 ? T(-1) : T(1)) * T(0.0371) * static_cast<T>(i * i));
  return v;
}

// The standard function, one value at a time: a volatile read keeps the loop scalar.
template <class T>
T once(T value) {
  volatile T v = value;
  return v;
}

template <class T>
void expectSame(T got, T want, T x) {
  if (std::isnan(want)) {
    EXPECT_TRUE(std::isnan(got)) << "at " << x;
  } else if (std::isinf(want) || want == T(0)) {
    EXPECT_EQ(got, want) << "at " << x;
    EXPECT_EQ(std::signbit(got), std::signbit(want)) << "at " << x;
  } else {
    EXPECT_NEAR(got, want, std::abs(want) * 8 * std::numeric_limits<T>::epsilon()) << "at " << x;
  }
}

template <class T>
class VectorMathTest : public ::testing::Test {};

using Types = ::testing::Types<float, double>;
TYPED_TEST_SUITE(VectorMathTest, Types);

TYPED_TEST(VectorMathTest, SinAndCosGiveTheStandardResults) {
  const auto x = values<TypeParam>();
  std::vector<TypeParam> s(x.size()), c(x.size());
  for (size_t i = 0; i != x.size(); ++i) s[i] = vmath::sin(x[i]);
  for (size_t i = 0; i != x.size(); ++i) c[i] = vmath::cos(x[i]);
  for (size_t i = 0; i != x.size(); ++i) {
    expectSame<TypeParam>(s[i], std::sin(once(x[i])), x[i]);
    expectSame<TypeParam>(c[i], std::cos(once(x[i])), x[i]);
  }
}

TYPED_TEST(VectorMathTest, Atan2GivesTheStandardResultsForEveryPair) {
  const auto v = values<TypeParam>();
  std::vector<TypeParam> y, x;
  for (auto a : v)
    for (auto b : v) {
      y.push_back(a);
      x.push_back(b);
    }
  std::vector<TypeParam> r(y.size());
  for (size_t i = 0; i != y.size(); ++i) r[i] = vmath::atan2(y[i], x[i]);
  for (size_t i = 0; i != y.size(); ++i) expectSame<TypeParam>(r[i], std::atan2(once(y[i]), once(x[i])), y[i]);
}

TYPED_TEST(VectorMathTest, AcosGivesTheStandardResults) {
  // from -1 to 1, then the special values, of which those outside of that range give NaN
  std::vector<TypeParam> x;
  for (int i = -128; i <= 128; ++i) x.push_back(static_cast<TypeParam>(i) / TypeParam(128));
  for (auto v : values<TypeParam>()) x.push_back(v);
  std::vector<TypeParam> r(x.size());
  for (size_t i = 0; i != x.size(); ++i) r[i] = vmath::acos(x[i]);
  for (size_t i = 0; i != x.size(); ++i) expectSame<TypeParam>(r[i], std::acos(once(x[i])), x[i]);
}

TEST(VectorMath, TakesOtherTypesAsTheStandardFunctionsDo) {
  EXPECT_DOUBLE_EQ(vmath::sin(1), std::sin(1));
  EXPECT_DOUBLE_EQ(vmath::cos(1), std::cos(1));
  EXPECT_DOUBLE_EQ(vmath::atan2(1, 2), std::atan2(1, 2));
  EXPECT_DOUBLE_EQ(vmath::acos(1), std::acos(1));
}

}  // namespace
