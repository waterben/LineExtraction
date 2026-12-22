//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file chain_types.hpp
/// @brief What the prototype line detector's chains are made of, without OpenCV so that kernels can read it.

#pragma once

namespace lsfm {
namespace detail {

/// @brief One pixel of a chain.
struct ChainPoint {
  short x = 0;  ///< @brief The column
  short y = 0;  ///< @brief The row

  /// @brief Compare two pixels.
  /// @return True for the same column and row.
  bool operator==(const ChainPoint&) const = default;
};

/// @brief A half-open range of the ordered point list.
struct PointRange {
  int begin = 0;  ///< @brief The index of the first point
  int end = 0;    ///< @brief The index behind the last point

  /// @brief Compare two ranges.
  /// @return True for the same begin and end.
  bool operator==(const PointRange&) const = default;
};

/// @brief A range of points and the line fitted to it, which has the normal (nx, ny) and passes through (cx, cy).
struct FittedRange {
  PointRange range{};  ///< @brief The points the line is fitted to
  float nx = 0.F;      ///< @brief The x component of the unit normal
  float ny = 0.F;      ///< @brief The y component of the unit normal
  float cx = 0.F;      ///< @brief The x coordinate of the points' centroid
  float cy = 0.F;      ///< @brief The y coordinate of the points' centroid
};

}  // namespace detail
}  // namespace lsfm
