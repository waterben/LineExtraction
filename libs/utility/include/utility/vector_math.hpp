//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file vector_math.hpp
/// @brief atan2, sin, cos and acos that GCC can vectorize in the release build.

#pragma once

#include <cmath>

// GCC vectorizes a loop over these functions where it knows that the C library has a form
// of them for several values at once (libmvec). glibc says so only under -ffast-math as a
// whole, and the release build keeps NaN and infinity working with
// -fno-finite-math-only. So the functions are declared here a second time, under names of
// their own, and only the loops that use these names are vectorized. This needs GCC, x86-64,
// glibc 2.35 and a build without errno for math functions, as fast-math is. Anywhere else,
// and with LSFM_NO_VECTOR_MATH defined, the names stand for the standard functions.
#if !defined(LSFM_NO_VECTOR_MATH) && defined(__GNUC__) && !defined(__clang__) && defined(__x86_64__) && \
    defined(__NO_MATH_ERRNO__) && defined(__GLIBC__)
#  if __GLIBC_PREREQ(2, 35)
#    define LSFM_VECTOR_MATH 1
#  endif
#endif

namespace lsfm {

/// @brief Math functions for loops over many values.
///
/// NaN, infinity and signed zeros give the same results as with the standard functions.
/// A vectorized loop can differ from them by a few units in the last place.
namespace vmath {

#ifdef LSFM_VECTOR_MATH

/// @brief The C library's functions, declared as having vector forms.
namespace detail {
extern "C" {
// NOLINTBEGIN(readability-identifier-naming)
__attribute__((simd("notinbranch"), const)) float lsfm_atan2f(float, float) noexcept __asm__("atan2f");
__attribute__((simd("notinbranch"), const)) double lsfm_atan2(double, double) noexcept __asm__("atan2");
__attribute__((simd("notinbranch"), const)) float lsfm_sinf(float) noexcept __asm__("sinf");
__attribute__((simd("notinbranch"), const)) double lsfm_sin(double) noexcept __asm__("sin");
__attribute__((simd("notinbranch"), const)) float lsfm_cosf(float) noexcept __asm__("cosf");
__attribute__((simd("notinbranch"), const)) double lsfm_cos(double) noexcept __asm__("cos");
__attribute__((simd("notinbranch"), const)) float lsfm_acosf(float) noexcept __asm__("acosf");
__attribute__((simd("notinbranch"), const)) double lsfm_acos(double) noexcept __asm__("acos");
// NOLINTEND(readability-identifier-naming)
}
}  // namespace detail

/// @brief Angle of the point (x, y) in [-PI, PI].
/// @param y Y coordinate
/// @param x X coordinate
/// @return The angle in radians
inline float atan2(float y, float x) { return detail::lsfm_atan2f(y, x); }
/// @copydoc atan2(float, float)
inline double atan2(double y, double x) { return detail::lsfm_atan2(y, x); }

/// @brief Sine.
/// @param x Angle in radians
/// @return The sine of @p x
inline float sin(float x) { return detail::lsfm_sinf(x); }
/// @copydoc sin(float)
inline double sin(double x) { return detail::lsfm_sin(x); }

/// @brief Cosine.
/// @param x Angle in radians
/// @return The cosine of @p x
inline float cos(float x) { return detail::lsfm_cosf(x); }
/// @copydoc cos(float)
inline double cos(double x) { return detail::lsfm_cos(x); }

/// @brief Arc cosine.
/// @param x Value in [-1, 1]
/// @return The angle in radians, in [0, PI]
inline float acos(float x) { return detail::lsfm_acosf(x); }
/// @copydoc acos(float)
inline double acos(double x) { return detail::lsfm_acos(x); }

/// @brief Other argument types give what the standard function gives.
/// @param y Y coordinate
/// @param x X coordinate
/// @return The angle in radians
template <class Y, class X>
inline auto atan2(Y y, X x) {
  return std::atan2(y, x);
}
/// @brief Other argument types give what the standard function gives.
/// @param x Angle in radians
/// @return The sine of @p x
template <class T>
inline auto sin(T x) {
  return std::sin(x);
}
/// @brief Other argument types give what the standard function gives.
/// @param x Angle in radians
/// @return The cosine of @p x
template <class T>
inline auto cos(T x) {
  return std::cos(x);
}
/// @brief Other argument types give what the standard function gives.
/// @param x Value in [-1, 1]
/// @return The angle in radians
template <class T>
inline auto acos(T x) {
  return std::acos(x);
}

#else

using std::acos;
using std::atan2;
using std::cos;
using std::sin;

#endif

}  // namespace vmath
}  // namespace lsfm
