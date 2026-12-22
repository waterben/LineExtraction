//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_edta.cpp
/// @brief Tests for the wrapper of the original ED detector, whose library this repository does not have.

#include <lsd/lsd_edta.hpp>

#include <gtest/gtest.h>

/// In place of EDLinesLib: one line along the diagonal of the image and one down its first column.
LS* DetectLinesByED(unsigned char* srcImg, int width, int height, int* pNoLS) {
  static LS lines[2];
  lines[0].ex = width - 1;
  lines[0].ey = height - 1;
  lines[1].ey = srcImg[0];
  *pNoLS = 2;
  return lines;
}

TEST(LsdEDTATest, TakesTheLinesOfTheLibrary) {
  lsfm::LsdEDTA<float> detector;
  detector.detect(cv::Mat(20, 30, CV_8UC3, cv::Scalar::all(15)));
  detector.detect(cv::Mat(20, 30, CV_8U, cv::Scalar(15)));
  ASSERT_EQ(detector.lineSegments().size(), 2U);
  EXPECT_NEAR(detector.lineSegments()[0].endPoint().x(), 29, 1e-4);
  EXPECT_NEAR(detector.lineSegments()[0].endPoint().y(), 19, 1e-4);
  EXPECT_NEAR(detector.lineSegments()[1].endPoint().y(), 15, 1e-4);
}

TEST(LsdEDTATest, HasNoOptions) {
  const lsfm::LsdEDTA<float> detector(lsfm::ValueManager::NameValueVector{});
  EXPECT_TRUE(detector.values().empty());
}
