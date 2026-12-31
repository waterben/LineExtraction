//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_check.cpp
/// @brief Tests of the range checks for parameter values.

#include <opencv2/core.hpp>
#include <utility/check.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <string>

namespace {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

TEST(CheckTest, ValuesInRangeAreReturned) {
  EXPECT_EQ(lsfm::checkAtLeast("gap", 0, 0), 0);
  EXPECT_EQ(lsfm::checkBetween("bins", 1, 1, 9), 1);
  EXPECT_EQ(lsfm::checkBetween("bins", 9, 1, 9), 9);
  EXPECT_EQ(lsfm::checkPositive("angle", 0.5, 90.0), 0.5);
  EXPECT_EQ(lsfm::checkPositive("angle", 90.0, 90.0), 90.0);
}

TEST(CheckTest, ValuesOutOfRangeAreRefused) {
  EXPECT_THROW(lsfm::checkAtLeast("gap", -1, 0), cv::Exception);
  EXPECT_THROW(lsfm::checkBetween("bins", 0, 1, 9), cv::Exception);
  EXPECT_THROW(lsfm::checkBetween("bins", 10, 1, 9), cv::Exception);
  EXPECT_THROW(lsfm::checkPositive("angle", 0.0, 90.0), cv::Exception);
  EXPECT_THROW(lsfm::checkPositive("angle", 90.5, 90.0), cv::Exception);
}

TEST(CheckTest, NotANumberIsRefused) {
  EXPECT_THROW(lsfm::checkAtLeast("distance", kNan, 0.0), cv::Exception);
  EXPECT_THROW(lsfm::checkBetween("density", kNan, 0.0, 1.0), cv::Exception);
  EXPECT_THROW(lsfm::checkPositive("angle", kNan, 90.0), cv::Exception);
}

TEST(CheckTest, TheMessageNamesParameterRangeAndValue) {
  try {
    lsfm::checkBetween("bins", 10, 1, 9);
    FAIL() << "10 was taken";
  } catch (const cv::Exception& error) {
    EXPECT_NE(std::string(error.what()).find("bins must be from 1 to 9, not 10"), std::string::npos) << error.what();
  }
}

}  // namespace
