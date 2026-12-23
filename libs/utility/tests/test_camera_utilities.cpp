//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_camera_utilities.cpp
/// @brief Tests for the stereo rectification and cropping helpers.

#include <utility/camera_utilities.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <string>
#include <vector>

namespace {

/// A directory of its own for the calibration files of one test.
class CameraUtilitiesTest : public ::testing::Test {
 protected:
  void SetUp() override {
    const std::string name = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    dir_ = std::filesystem::path(::testing::TempDir()) / ("camera_utilities_" + name);
    std::filesystem::create_directories(dir_);
  }

  void TearDown() override { std::filesystem::remove_all(dir_); }

  std::string path(const std::string& name) const { return (dir_ / name).string(); }

  // two equal cameras side by side, so rectification leaves the images as they are
  void writeCalibration() const {
    const cv::Mat camera = (cv::Mat_<double>(3, 3) << 50, 0, 20, 0, 50, 15, 0, 0, 1);
    const cv::Mat distortion = cv::Mat::zeros(1, 5, CV_64F);
    cv::FileStorage intrinsic(path("intrinsic.yml"), cv::FileStorage::WRITE);
    intrinsic << "M1" << camera << "D1" << distortion << "M2" << camera << "D2" << distortion;
    cv::FileStorage extrinsic(path("extrinsic.yml"), cv::FileStorage::WRITE);
    extrinsic << "R" << cv::Mat::eye(3, 3, CV_64F) << "T" << (cv::Mat_<double>(3, 1) << -1, 0, 0);
  }

  void writePreprocessing() const {
    const cv::Mat size = (cv::Mat_<int>(2, 1) << 40, 30);
    cv::FileStorage file(path("preprocessing.yml"), cv::FileStorage::WRITE);
    file << "B" << (cv::Mat_<int>(2, 1) << 3, 5) << "S1" << size << "S2" << size;
  }

  std::filesystem::path dir_{};
};

}  // namespace

TEST_F(CameraUtilitiesTest, FindsTheBorderOnEverySide) {
  cv::Mat img(40, 80, CV_8U, cv::Scalar(255));
  img.rowRange(0, 3).setTo(0);
  img.rowRange(38, 40).setTo(0);
  img.colRange(0, 5).setTo(0);
  img.colRange(76, 80).setTo(0);
  std::vector<int> border;
  lsfm::findBlackCroppingArea<uchar>(img, border);
  // the first two sides are positions: the last black row and column
  EXPECT_EQ(border, (std::vector<int>{2, 2, 4, 4}));
}

TEST_F(CameraUtilitiesTest, RectifiesAndCropsAnImage) {
  writeCalibration();
  writePreprocessing();
  lsfm::StereoPreprocessor preprocessor(path("intrinsic.yml"), path("extrinsic.yml"), path("preprocessing.yml"));
  ASSERT_TRUE(preprocessor.isValid());
  EXPECT_EQ(preprocessor.sizeFull, cv::Size(40, 30));
  EXPECT_EQ(preprocessor.sizeCropped, cv::Size(30, 24));
  const cv::Mat img(30, 40, CV_8U, cv::Scalar(100));
  EXPECT_EQ(preprocessor.preprocessImage(img, 0).size(), cv::Size(30, 24));
  EXPECT_EQ(preprocessor.preprocessImage(img, 1).size(), cv::Size(30, 24));
}

TEST_F(CameraUtilitiesTest, IsNotValidWithoutTheCalibration) {
  writePreprocessing();
  lsfm::StereoPreprocessor preprocessor(path("intrinsic.yml"), path("extrinsic.yml"), path("preprocessing.yml"));
  EXPECT_FALSE(preprocessor.isValid());
}

TEST_F(CameraUtilitiesTest, IsNotValidWithoutThePreprocessingFile) {
  writeCalibration();
  lsfm::StereoPreprocessor preprocessor(path("intrinsic.yml"), path("extrinsic.yml"), path("preprocessing.yml"));
  EXPECT_FALSE(preprocessor.isValid());
}
