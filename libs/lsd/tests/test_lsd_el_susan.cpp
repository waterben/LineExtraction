//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_el_susan.cpp
/// @brief Test of LsdEL with the SUSAN gradient, which wraps code under another license.

#include <lsd/lsd_el_susan.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

TEST(ElSusan, FindsTheSidesOfASquare) {
  cv::Mat image(128, 128, CV_8U, cv::Scalar(40));
  cv::rectangle(image, cv::Rect(32, 32, 64, 64), cv::Scalar(210), cv::FILLED);

  lsfm::ElSusanVariants<double>::Susan detector;
  detector.detect(image);

  EXPECT_GE(detector.lineSegments().size(), 4U);
}

// The types without SUSAN come with the same name as in ElVariants.
TEST(ElSusan, KeepsTheOtherVariants) {
  static_assert(std::is_same_v<lsfm::ElSusanVariants<double>::Rmg, lsfm::ElVariants<double>::Rmg>);
}
