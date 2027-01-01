//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file index.hpp
/// @brief Index and coordinate conversion utilities for edge detection.
/// Provides utilities for converting between linear indices, 2D points, and coordinates
/// in images, along with helper functions for accessing matrix elements by index.

#pragma once

#include <geometry/point.hpp>

namespace lsfm {

/// @brief Linear index type for image pixels
typedef size_t index_type;

/// @brief Vector of linear indices
typedef std::vector<index_type> IndexVector;

/// @brief Check if two values have opposite signs.
/// @tparam T Numeric type
/// @param a First value
/// @param b Second value
/// @return True if exactly one of the two is negative; zero counts as positive
template <class T>
inline bool neg_sign(T a, T b) {
  return (a ^ b) < 0;
}

/// @brief Check if two floats have opposite signs using bitwise operations.
/// @param a First float value
/// @param b Second float value
/// @return True if values have opposite signs
inline bool neg_sign(float a, float b) { return std::signbit(a) ^ std::signbit(b); }

/// @brief Check if two doubles have opposite signs using bitwise operations.
/// @param a First double value
/// @param b Second double value
/// @return True if values have opposite signs
inline bool neg_sign(double a, double b) { return std::signbit(a) ^ std::signbit(b); }

/// @brief Set a matrix element by linear index.
/// @tparam MT Matrix element data type
/// @param m The matrix to modify
/// @param i Linear index into flattened matrix
/// @param val Value to set
template <class MT>
inline void set(cv::Mat& m, index_type i, MT val) {
  m.ptr<MT>()[i] = val;
}

/// @brief Get a matrix element by linear index.
/// @tparam MT Matrix element data type
/// @param m The matrix to read from
/// @param i Linear index into flattened matrix
/// @param val Output reference to store the value
template <class MT>
inline void get(const cv::Mat& m, index_type i, MT& val) {
  val = m.ptr<MT>()[i];
}

/// @brief Get a matrix element by linear index with direct return.
/// @tparam MT Matrix element data type
/// @param m The matrix to read from
/// @param i Linear index into flattened matrix
/// @return The value at the linear index
template <class MT>
inline MT get(const cv::Mat& m, index_type i) {
  return m.ptr<MT>()[i];
}

/// @brief Get X coordinate from linear index.
/// @tparam T Output coordinate type
/// @param idx Linear index in image
/// @param cols Number of columns in image
/// @return X coordinate (column index)
template <class T>
inline T getX(index_type idx, int cols) {
  return static_cast<T>(idx % static_cast<index_type>(cols));
}

/// @brief Get Y coordinate from linear index.
/// @tparam T Output coordinate type
/// @param idx Linear index in image
/// @param cols Number of columns in image
/// @return Y coordinate (row index)
template <class T>
inline T getY(index_type idx, int cols) {
  return static_cast<T>(idx / static_cast<index_type>(cols));
}

/// @brief Convert linear index to 2D point.
/// @tparam PT Point type (cv::Point, Vec2, etc.)
/// @param idx Linear index in image
/// @param p Output point with (x,y) = (col, row)
/// @param cols Number of columns in image
template <class PT>
inline void index2Point(index_type idx, PT& p, int cols) {
  div_t r = std::div(static_cast<int>(idx), cols);
  set(p, r.rem, r.quot);
  // set(p, static_cast<int>(idx % cols), static_cast<int>(idx / cols));
}

/// @brief Batch convert linear indices to 2D points.
/// @tparam PT Point type
/// @param beg Beginning iterator of indices
/// @param end Ending iterator of indices
/// @param data Output point array
/// @param cols Number of columns in image
template <class PT>
inline void index2Point(const index_type* beg, const index_type* end, PT* data, int cols) {
  for (; beg != end; ++beg, ++data) {
    index2Point(*beg, *data, cols);
  }
}

/// @brief Convert cv::Point to linear index.
/// @param p The 2D point (x,y)
/// @param idx Output linear index
/// @param cols Number of columns in image
inline void point2Index(const cv::Point& p, index_type& idx, int cols) {
  idx = static_cast<index_type>(p.y) * static_cast<index_type>(cols) + static_cast<index_type>(p.x);
}

/// @brief Convert Vec2i to linear index.
/// @param p The 2D point vector
/// @param idx Output linear index
/// @param cols Number of columns in image
inline void point2Index(const Vec2i& p, index_type& idx, int cols) {
  idx = static_cast<index_type>(p.y()) * static_cast<index_type>(cols) + static_cast<index_type>(p.x());
}

/// @brief Convert generic 2D point to linear index with rounding.
/// @tparam PT Generic point type with x() and y() accessors
/// @param p The 2D point
/// @param idx Output linear index
/// @param cols Number of columns in image
template <class PT>
inline void point2Index(const PT& p, index_type& idx, int cols) {
  idx = std::round(getY(p)) * cols + std::round(getX(p));
}

/// @brief Convert a 2D point to a linear index and return it.
///
/// Coordinates that are not integers are rounded to the nearest pixel.
/// @param p The 2D point (x,y)
/// @param cols Number of columns in image
/// @return Linear index
/// @{
inline index_type point2Index(const cv::Point& p, int cols) {
  return static_cast<index_type>(p.y) * static_cast<index_type>(cols) + static_cast<index_type>(p.x);
}

inline index_type point2Index(const Vec2i& p, int cols) {
  return static_cast<index_type>(p.y()) * static_cast<index_type>(cols) + static_cast<index_type>(p.x());
}

template <class PT>
inline index_type point2Index(const PT& p, int cols) {
  return static_cast<index_type>(round(getY(p))) * static_cast<index_type>(cols) +
         static_cast<index_type>(round(getX(p)));
}
/// @}

/// @brief Convert a range of points to linear indices.
///
/// @tparam PT Point type
/// @param beg First point of the range
/// @param end One past the last point of the range
/// @param data Output array with room for one index per point
/// @param cols Number of columns of the image
template <class PT>
inline void point2Index(const PT* beg, const PT* end, index_type* data, int cols) {
  for (; beg != end; ++beg, ++data) {
    point2Index(*beg, *data, cols);
  }
}

/// @brief Utility for converting between linear indices and 2D points.
/// Provides static methods for bidirectional conversion between
/// index_type linear indices and PT point types.
/// @tparam PT Point type (cv::Point, Vec2, etc.)
template <class PT>
struct IndexConvert {
  /// @brief Convert one linear index to a point.
  ///
  /// @param idx Linear index into the image
  /// @param p Output point
  /// @param cols Number of columns of the image
  static inline void toPoint(index_type idx, PT& p, int cols) { index2Point(idx, p, cols); }

  /// @brief Convert one linear index to a point, for an image as wide as a matrix.
  ///
  /// @param idx Linear index into the image
  /// @param p Output point
  /// @param tmp Matrix whose column count is used
  static inline void toPoint(index_type idx, PT& p, const cv::Mat& tmp) { index2Point(idx, p, tmp.cols); }

  /// @brief Convert one linear index and return the point.
  ///
  /// @tparam COL int or cv::Mat
  /// @param idx Linear index into the image
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  /// @return The point
  template <class COL>
  static inline PT toPoint(index_type idx, const COL& cols) {
    PT ret;
    toPoint(idx, ret, cols);
    return ret;
  }

  /// @brief Convert an array of linear indices to points.
  ///
  /// @tparam COL int or cv::Mat
  /// @param beg First index of the range
  /// @param end One past the last index of the range
  /// @param data Output array with room for one point per index
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  template <class COL>
  static inline void toPoint(const index_type* beg, const index_type* end, PT* data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toPoint(*beg, *data, cols);
  }

  /// @brief Convert an iterator range of linear indices to points.
  ///
  /// @tparam ITERA Input iterator over indices
  /// @tparam ITERB Output iterator over points
  /// @tparam COL int or cv::Mat
  /// @param beg First index of the range
  /// @param end One past the last index of the range
  /// @param data First output point; the output must be large enough
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  template <class ITERA, class ITERB, class COL>
  static inline void toPoint(ITERA beg, ITERA end, ITERB data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toPoint(*beg, *data, cols);
  }

  /// @brief Convert a container of linear indices to a new container of points.
  ///
  /// @tparam IVT Contiguous container of indices
  /// @tparam VT Contiguous, resizable container of points
  /// @tparam COL int or cv::Mat
  /// @param idx Indices to convert
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  /// @return One point per index, in the same order
  template <class IVT, class VT, class COL>
  static inline VT toPointV(const IVT& idx, const COL& cols) {
    VT ret;
    if (idx.empty()) return ret;
    size_t s = idx.size();
    ret.resize(s);
    toPoint(&idx[0], &idx[0] + s, &ret[0], cols);
    return ret;
  }

  /// @brief Convert a container of linear indices into a given container of points.
  ///
  /// An empty input leaves the output unchanged, not empty.
  ///
  /// @tparam IVT Contiguous container of indices
  /// @tparam VT Contiguous, resizable container of points
  /// @tparam COL int or cv::Mat
  /// @param idx Indices to convert
  /// @param ret Output, resized to the number of indices
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  template <class IVT, class VT, class COL>
  static inline void toPointV(const IVT& idx, VT& ret, const COL& cols) {
    if (idx.empty()) return;
    size_t s = idx.size();
    ret.resize(s);
    toPoint(&idx[0], &idx[0] + s, &ret[0], cols);
  }

  /// @brief Convert one point to a linear index.
  ///
  /// @param p Point to convert
  /// @param idx Output linear index
  /// @param cols Number of columns of the image
  static inline void toIndex(const PT& p, index_type& idx, int cols) { point2Index(p, idx, cols); }

  /// @brief Convert one point and return the linear index.
  ///
  /// @param p Point to convert
  /// @param cols Number of columns of the image
  /// @return The linear index
  static inline index_type toIndex(const PT& p, int cols) { return point2Index(p, cols); }

  /// @brief Convert one point to a linear index, for an image as wide as a matrix.
  ///
  /// @param p Point to convert
  /// @param idx Output linear index
  /// @param tmp Matrix whose column count is used
  static inline void toIndex(const PT& p, index_type& idx, const cv::Mat& tmp) { point2Index(p, idx, tmp.cols); }

  /// @brief Convert one point and return the linear index, for an image as wide as a matrix.
  ///
  /// @param p Point to convert
  /// @param tmp Matrix whose column count is used
  /// @return The linear index
  static inline index_type toIndex(const PT& p, const cv::Mat& tmp) { return point2Index(p, tmp.cols); }

  /// @brief Convert an array of points to linear indices.
  ///
  /// @tparam COL int or cv::Mat
  /// @param beg First point of the range
  /// @param end One past the last point of the range
  /// @param data Output array with room for one index per point
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  template <class COL>
  static inline void toIndex(const PT* beg, const PT* end, index_type* data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toIndex(*beg, *data, cols);
  }

  /// @brief Convert an iterator range of points to linear indices.
  ///
  /// @tparam ITERA Input iterator over points
  /// @tparam ITERB Output iterator over indices
  /// @tparam COL int or cv::Mat
  /// @param beg First point of the range
  /// @param end One past the last point of the range
  /// @param data First output index; the output must be large enough
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  template <class ITERA, class ITERB, class COL>
  static inline void toIndex(ITERA beg, ITERA end, ITERB data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toIndex(*beg, *data, cols);
  }

  /// @brief Convert a container of points to a new container of linear indices.
  ///
  /// @tparam IVT Contiguous container of points
  /// @tparam VT Contiguous, resizable container of indices
  /// @tparam COL int or cv::Mat
  /// @param p Points to convert
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  /// @return One index per point, in the same order
  template <class IVT, class VT, class COL>
  static inline VT toIndexV(const IVT& p, const COL& cols) {
    VT ret;
    if (p.empty()) return ret;
    size_t s = p.size();
    ret.resize(s);
    toIndex(&p[0], &p[0] + s, &ret[0], cols);
    return ret;
  }

  /// @brief Convert a container of points into a given container of linear indices.
  ///
  /// An empty input leaves the output unchanged, not empty.
  ///
  /// @tparam IVT Contiguous container of points
  /// @tparam VT Contiguous, resizable container of indices
  /// @tparam COL int or cv::Mat
  /// @param p Points to convert
  /// @param ret Output, resized to the number of points
  /// @param cols Number of columns of the image, as int or as a cv::Mat of that width
  template <class IVT, class VT, class COL>
  static inline void toIndexV(const IVT& p, VT& ret, const COL& cols) {
    if (p.empty()) return;
    size_t s = p.size();
    ret.resize(s);
    toIndex(&p[0], &p[0] + s, &ret[0], cols);
  }

  /// @brief Convert the indices of edge pixels to points, without refining their position.
  ///
  /// This is the converter interface that sub-pixel estimators also provide; here only the width of the magnitude
  /// map is used.
  ///
  /// @param beg First index of the range
  /// @param end One past the last index of the range
  /// @param data Output array with room for one point per index
  /// @param mag Magnitude map; its column count is used
  static inline void convert(
      const index_type* beg, const index_type* end, PT* data, const cv::Mat& mag, const cv::Mat& = cv::Mat()) {
    for (; beg != end; ++beg, ++data) toPoint(*beg, *data, mag);
  }

  /// @brief Same as convert(), for callers that pass a direction map.
  ///
  /// @param beg First index of the range
  /// @param end One past the last index of the range
  /// @param data Output array with room for one point per index
  /// @param mag Magnitude map; its column count is used
  /// @param dir Direction map, ignored
  static inline void convertDir(
      const index_type* beg, const index_type* end, PT* data, const cv::Mat& mag, const cv::Mat& dir = cv::Mat()) {
    convert(beg, end, data, mag, dir);
  }
};

/// @brief IndexConvert specialization for identity index-to-index conversion.
/// Performs pass-through operations when PT is index_type itself.
template <>
struct IndexConvert<index_type> {
  static inline void toPoint(index_type idx, index_type& p, int /*cols*/) { p = idx; }

  static inline void toPoint(index_type idx, index_type& p, const cv::Mat& /*tmp*/) { p = idx; }

  template <class COL>
  static inline index_type toPoint(index_type idx, const COL& cols) {
    static_cast<void>(cols);
    return idx;
  }

  template <class COL>
  static inline void toPoint(const index_type* beg, const index_type* end, index_type* data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toPoint(*beg, *data, cols);
  }

  template <class ITERA, class ITERB, class COL>
  static inline void toPoint(ITERA beg, ITERA end, ITERB data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toPoint(*beg, *data, cols);
  }

  template <class IVT, class VT, class COL>
  static inline VT toPointV(const IVT& idx, const COL& cols) {
    VT ret;
    if (idx.empty()) return ret;
    size_t s = idx.size();
    ret.resize(s);
    toPoint(&idx[0], &idx[0] + s, &ret[0], cols);
    return ret;
  }

  template <class IVT, class VT, class COL>
  static inline void toPointV(const IVT& idx, VT& ret, const COL& cols) {
    if (idx.empty()) return;
    size_t s = idx.size();
    ret.resize(s);
    toPoint(&idx[0], &idx[0] + s, &ret[0], cols);
  }

  static inline void toIndex(const index_type& p, index_type& idx, int /*cols*/) { idx = p; }

  static inline index_type toIndex(const index_type& p, int /*cols*/) { return p; }

  static inline void toIndex(const index_type& p, index_type& idx, const cv::Mat& /*tmp*/) { idx = p; }

  static inline index_type toIndex(const index_type& p, const cv::Mat& /*tmp*/) { return p; }

  template <class COL>
  static inline void toIndex(const index_type* beg, const index_type* end, index_type* data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toIndex(*beg, *data, cols);
  }

  template <class ITERA, class ITERB, class COL>
  static inline void toIndex(ITERA beg, ITERA end, ITERB data, const COL& cols) {
    for (; beg != end; ++beg, ++data) toIndex(*beg, *data, cols);
  }

  template <class IVT, class VT, class COL>
  static inline VT toIndexV(const IVT& p, const COL& cols) {
    VT ret;
    if (p.empty()) return ret;
    size_t s = p.size();
    ret.resize(s);
    toIndex(&p[0], &p[0] + s, &ret[0], cols);
    return ret;
  }

  template <class IVT, class VT, class COL>
  static inline void toIndexV(const IVT& p, VT& ret, const COL& cols) {
    if (p.empty()) return;
    size_t s = p.size();
    ret.resize(s);
    toIndex(&p[0], &p[0] + s, &ret[0], cols);
  }

  static inline void convert(const index_type* beg,
                             const index_type* end,
                             index_type* data,
                             const cv::Mat& mag,
                             const cv::Mat& /*dmap*/ = cv::Mat()) {
    for (; beg != end; ++beg, ++data) toPoint(*beg, *data, mag);
  }

  static inline void convertDir(const index_type* beg,
                                const index_type* end,
                                index_type* data,
                                const cv::Mat& mag,
                                const cv::Mat& dir = cv::Mat()) {
    convert(beg, end, data, mag, dir);
  }
};


/// @brief Pass on a point that already is a Vec2.
///
/// @tparam T Coordinate type
/// @param v Point
/// @return The same object
template <class T>
inline Vec2<T>& toVec2(Vec2<T>& v) {
  return v;
}

/// @brief Pass on a constant point that already is a Vec2.
///
/// @tparam T Coordinate type
/// @param v Point
/// @return The same object
template <class T>
inline const Vec2<T>& toVec2(const Vec2<T>& v) {
  // NOLINTNEXTLINE(bugprone-return-const-ref-from-parameter): a point that already has the type is passed on.
  return v;
}

/// @brief Copy a point into a Vec2 of the same coordinate type.
///
/// @tparam T Coordinate type
/// @param v Point to copy
/// @param ret Output
template <class T>
inline void toVec2(const Vec2<T>& v, Vec2<T>& ret) {
  ret = v;
}

/// @brief Tell whether two arguments have the same type; this overload takes two of one type.
///
/// @tparam T Type of both arguments
/// @return True
template <class T>
inline bool is_same(const T&, const T&) {
  return true;
}

/// @brief Tell whether two arguments have the same type; this overload takes two of different types.
///
/// @tparam A Type of the first argument
/// @tparam B Type of the second argument
/// @return False
template <class A, class B>
inline bool is_same(const A&, const B&) {
  return false;
}

}  // namespace lsfm
