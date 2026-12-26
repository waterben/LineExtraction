//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file check.hpp
/// @brief Range checks for parameter values.

#pragma once

#include <opencv2/core.hpp>

#include <sstream>

namespace lsfm {

/// @brief Refuse a parameter value below a bound.
/// @tparam T Number type.
/// @param name Name of the parameter, for the message.
/// @param value Value to check.
/// @param low Lowest allowed value.
/// @return The value.
/// @throws cv::Exception If the value is lower or not a number.
template <class T>
inline T checkAtLeast(const char* name, T value, T low) {
  if (!(value >= low)) {
    std::ostringstream text;
    text << name << " must be at least " << low << ", not " << value;
    CV_Error(cv::Error::StsOutOfRange, text.str());
  }
  return value;
}

/// @brief Refuse a parameter value outside of a range.
/// @tparam T Number type.
/// @param name Name of the parameter, for the message.
/// @param value Value to check.
/// @param low Lowest allowed value.
/// @param high Highest allowed value.
/// @return The value.
/// @throws cv::Exception If the value is outside or not a number.
template <class T>
inline T checkBetween(const char* name, T value, T low, T high) {
  if (!(value >= low && value <= high)) {
    std::ostringstream text;
    text << name << " must be from " << low << " to " << high << ", not " << value;
    CV_Error(cv::Error::StsOutOfRange, text.str());
  }
  return value;
}

/// @brief Refuse a parameter value that is not above zero, or above a bound.
/// @tparam T Number type.
/// @param name Name of the parameter, for the message.
/// @param value Value to check.
/// @param high Highest allowed value.
/// @return The value.
/// @throws cv::Exception If the value is zero, negative, too high or not a number.
template <class T>
inline T checkPositive(const char* name, T value, T high) {
  if (!(value > T(0) && value <= high)) {
    std::ostringstream text;
    text << name << " must be above 0 and at most " << high << ", not " << value;
    CV_Error(cv::Error::StsOutOfRange, text.str());
  }
  return value;
}

}  // namespace lsfm
