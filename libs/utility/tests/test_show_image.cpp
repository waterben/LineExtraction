//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_show_image.cpp
/// @brief Unit tests for showing images, or saving them where no window can open.

#include <opencv2/core/core.hpp>
#include <opencv2/imgcodecs/imgcodecs.hpp>
#include <utility/show_image.hpp>
#include <utility/test_images.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <string>

using namespace lsfm;

/// @brief Every depth maps to the 8 bit values cv::imshow displays.
TEST(ShowImageTest, DisplayedImageScalesLikeImshow) {
  auto displayed = [](int type, double value) {
    return static_cast<int>(displayedImage(cv::Mat(1, 1, type, cv::Scalar(value))).at<uchar>(0));
  };
  EXPECT_EQ(displayed(CV_8U, 200), 200);
  EXPECT_EQ(displayed(CV_8S, -128), 0);
  EXPECT_EQ(displayed(CV_16U, 65280), 255);
  EXPECT_EQ(displayed(CV_16S, 0), 128);
  EXPECT_EQ(displayed(CV_32F, 1), 255);
  EXPECT_EQ(displayed(CV_64F, 0.2), 51);
  EXPECT_EQ(displayedImage(cv::Mat(2, 3, CV_32FC3)).type(), CV_8UC3);
}

/// @brief A window name with spaces and slashes makes one readable file name in the folder of the program.
TEST(ShowImageTest, ImageFileNamesTheWindow) {
  TestImages::init("/somewhere/my_program");
  const std::filesystem::path folder = std::filesystem::path("results") / "my_program";
  EXPECT_EQ(imageFile("nms - Sobel (3x3)"), folder / "nms_-_Sobel_3x3.png");
  EXPECT_EQ(imageFile("a/b"), folder / "a_b.png");
  EXPECT_EQ(imageFile("Quad3 -"), folder / "Quad3.png");
}

/// @brief Without windows the image is written, the last one of a name stays, and nothing waits for a key.
TEST(ShowImageTest, SavesWhereNoWindowOpens) {
  if (hasWindows("image")) GTEST_SKIP() << "OpenCV can open windows here";
  std::filesystem::current_path(::testing::TempDir());
  TestImages::init("save_program");

  showImage("gray", cv::Mat(4, 5, CV_32F, cv::Scalar(0)));
  showImage("gray", cv::Mat(4, 5, CV_32F, cv::Scalar(0.2)));
  const cv::Mat saved = cv::imread(imageFile("gray").string(), cv::IMREAD_UNCHANGED);
  ASSERT_EQ(saved.size(), cv::Size(5, 4));
  EXPECT_EQ(cv::countNonZero(saved != 51), 0);

  EXPECT_EQ(waitForKey(), 'q');
  EXPECT_EQ(waitForKey(1), -1);
}
