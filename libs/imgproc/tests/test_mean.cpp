//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_mean.cpp
/// @brief Unit tests for mean filtering.

#include <imgproc/mean.hpp>
#include <opencv2/opencv.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

using namespace lsfm;
using namespace cv;

class MeanTest : public ::testing::Test {
 protected:
  MeanTest() : test_img() {}

  void SetUp() override {
    // Create test image with gradient
    test_img = Mat::zeros(10, 10, CV_32F);
    for (int y = 0; y < 10; ++y) {
      for (int x = 0; x < 10; ++x) {
        test_img.at<float>(y, x) = static_cast<float>(x) + static_cast<float>(y) * 0.1f;  // Simple gradient
      }
    }
  }

  Mat test_img;
};

TEST_F(MeanTest, HorizontalLineSegment) {
  // Create horizontal line segment from (1,5) to (8,5)
  LineSegment<float> line(Point2f(1, 5), Point2f(8, 5));

  // Calculate mean along the line
  float mean_val = Mean<float, float>::process(test_img, line, 1.0f);

  // Expected mean should be around the middle x coordinate at y=5
  float expected = (1 + 8) / 2.0f + 5 * 0.1f;  // x_avg + y * 0.1

  EXPECT_NEAR(mean_val, expected, 0.5f);
}

TEST_F(MeanTest, VerticalLineSegment) {
  // Create vertical line segment from (5,1) to (5,8)
  LineSegment<float> line(Point2f(5, 1), Point2f(5, 8));

  // Calculate mean along the line
  float mean_val = Mean<float, float>::process(test_img, line, 1.0f);

  // Expected mean should be around x=5 and middle y coordinate
  float expected = 5 + (1 + 8) / 2.0f * 0.1f;  // x + y_avg * 0.1

  EXPECT_NEAR(mean_val, expected, 0.5f);
}

TEST_F(MeanTest, DiagonalLineSegment) {
  // Create diagonal line segment from (2,2) to (7,7)
  LineSegment<float> line(Point2f(2, 2), Point2f(7, 7));

  // Calculate mean along the line
  float mean_val = Mean<float, float>::process(test_img, line, 1.0f);

  // For diagonal line, x and y change proportionally
  float expected = (2 + 7) / 2.0f + (2 + 7) / 2.0f * 0.1f;  // avg_x + avg_y * 0.1

  EXPECT_NEAR(mean_val, expected, 0.5f);
}

TEST_F(MeanTest, MeanAndVariance) {
  // Create horizontal line with uniform values for simple variance test
  Mat uniform_img = Mat::ones(5, 10, CV_32F) * 3.0f;  // All pixels = 3.0

  LineSegment<float> line(Point2f(1, 2), Point2f(8, 2));

  float variance;
  float mean_val = Mean<float, float>::process(variance, uniform_img, line, 1.0f);

  EXPECT_NEAR(mean_val, 3.0f, 1e-6);
  EXPECT_NEAR(variance, 0.0f, 1e-6);  // Variance should be 0 for uniform values
}

TEST_F(MeanTest, ShortLineSegment) {
  // Create very short line segment
  LineSegment<float> line(Point2f(5, 5), Point2f(5.1f, 5.1f));

  // Calculate mean along the line
  float mean_val = Mean<float, float>::process(test_img, line, 0.1f);

  // Should be close to the value at (5,5)
  float expected = 5 + 5 * 0.1f;

  EXPECT_NEAR(mean_val, expected, 0.2f);
}

TEST_F(MeanTest, LineOutsideBounds) {
  // Create line segment that goes outside image bounds
  LineSegment<float> line(Point2f(-1, 5), Point2f(15, 5));

  // Should still work due to trimming to box
  float mean_val = Mean<float, float>::process(test_img, line, 1.0f);

  // Should be a reasonable value (not NaN or infinite)
  EXPECT_TRUE(std::isfinite(mean_val));
  EXPECT_GE(mean_val, 0.0f);
}

template <class FT>
class FastMeanTest : public ::testing::Test {
 protected:
  typedef LineSegment<FT> Segment;

  static constexpr int kCols = 9;
  static constexpr int kRows = 7;
  static constexpr float kOutside = std::numeric_limits<float>::quiet_NaN();

  /// An image of the plane 10 + 3x + 2y; the pixels around it are not a number, which spoils
  /// any sample that reads them, even with no weight.
  FastMeanTest() : outer(kRows + 8, kCols + 8, CV_32F, cv::Scalar(kOutside)), image() {
    image = outer(cv::Rect(4, 4, kCols, kRows));
    for (int y = 0; y != kRows; ++y) {
      for (int x = 0; x != kCols; ++x) image.at<float>(y, x) = static_cast<float>(10 + 3 * x + 2 * y);
    }
  }

  static Segment segment(double x1, double y1, double x2, double y2) {
    return Segment(Vec2<FT>(static_cast<FT>(x1), static_cast<FT>(y1)),
                   Vec2<FT>(static_cast<FT>(x2), static_cast<FT>(y2)));
  }

  template <class IP>
  void expectInside(const Segment& l, FT dist) const {
    std::vector<FT> values;
    FastMean<FT, float, IP>::process(values, image, l, dist);
    for (FT v : values) {
      ASSERT_GE(v, static_cast<FT>(9.99));
      ASSERT_LE(v, static_cast<FT>(10 + 3 * (kCols - 1) + 2 * (kRows - 1)) + static_cast<FT>(0.01));
    }
    FT sum = 0, variance = -1;
    for (FT v : values) sum += v;
    const FT mean = values.empty() ? 0 : sum / static_cast<FT>(values.size());
    const FT given = FastMean<FT, float, IP>::process(image, l, dist);
    const FT with_variance = FastMean<FT, float, IP>::process(variance, image, l, dist);
    ASSERT_EQ(given, mean);
    ASSERT_EQ(with_variance, mean);
    ASSERT_GE(variance, 0);
  }

  cv::Mat outer, image;
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(FastMeanTest, FloatTypes);

TYPED_TEST(FastMeanTest, FastMeanStaysInsideTheImage) {
  cv::RNG rng(3);
  for (int i = 0; i != 5000; ++i) {
    const auto l = this->segment(rng.uniform(-6.0, 15.0), rng.uniform(-6.0, 13.0), rng.uniform(-6.0, 15.0),
                                 rng.uniform(-6.0, 13.0));
    const TypeParam dist = static_cast<TypeParam>(rng.uniform(1, 4));
    this->template expectInside<NearestInterpolator<TypeParam, float>>(l, dist);
    this->template expectInside<RoundNearestInterpolator<TypeParam, float>>(l, dist);
    this->template expectInside<FastRoundNearestInterpolator<TypeParam, float>>(l, dist);
    this->template expectInside<LinearInterpolator<TypeParam, float>>(l, dist);
    this->template expectInside<CubicInterpolator<TypeParam, float>>(l, dist);
  }
}

TYPED_TEST(FastMeanTest, SamplesFollowTheLine) {
  for (int step = 1; step != 4; ++step) {
    const TypeParam dist = static_cast<TypeParam>(step);
    std::vector<TypeParam> values;
    // y = x / 2 + 1, sampled at whole x from 1 on
    FastMean<TypeParam, float>::process(values, this->image, this->segment(1, 1.5, 7, 4.5), dist);
    ASSERT_EQ(values.size(), static_cast<size_t>((6 + step - 1) / step));
    const int first = 1 + (6 % step) / 2;
    for (size_t i = 0; i != values.size(); ++i) {
      const double x = first + step * static_cast<int>(i);
      EXPECT_NEAR(values[i], 10 + 3 * x + 2 * (x / 2 + 1), 1e-3);
    }
    // x = 7 - y / 2, sampled at whole y
    FastMean<TypeParam, float>::process(values, this->image, this->segment(6.5, 1, 4.5, 5), dist);
    const int first_row = 1 + (4 % step) / 2;
    ASSERT_FALSE(values.empty());
    for (size_t i = 0; i != values.size(); ++i) {
      const double y = first_row + step * static_cast<int>(i);
      EXPECT_NEAR(values[i], 10 + 3 * (7 - y / 2) + 2 * y, 1e-3);
    }
  }
}

TYPED_TEST(FastMeanTest, SamplesTheLastRowAndColumn) {
  std::vector<TypeParam> values;
  FastMean<TypeParam, float>::process(values, this->image, this->segment(8, 0, 8, 6));
  ASSERT_EQ(values.size(), 6u);
  for (size_t y = 0; y != values.size(); ++y) EXPECT_NEAR(values[y], 34 + 2 * static_cast<int>(y), 1e-3);
  FastMean<TypeParam, float>::process(values, this->image, this->segment(0, 6, 8, 6));
  ASSERT_EQ(values.size(), 8u);
  for (size_t x = 0; x != values.size(); ++x) EXPECT_NEAR(values[x], 22 + 3 * static_cast<int>(x), 1e-3);
  FastMean<TypeParam, float, CubicInterpolator<TypeParam, float>>::process(values, this->image,
                                                                           this->segment(7, 0, 7, 6));
  ASSERT_EQ(values.size(), 6u);
  for (size_t y = 0; y != values.size(); ++y) EXPECT_NEAR(values[y], 31 + 2 * static_cast<int>(y), 1e-3);
}

TYPED_TEST(FastMeanTest, NothingInsideTheImage) {
  TypeParam variance = 5;
  EXPECT_EQ((FastMean<TypeParam, float>::process(variance, this->image, this->segment(-5, -3, 15, -2))), 0);
  EXPECT_EQ(variance, 0);
  std::vector<TypeParam> values(3);
  FastMean<TypeParam, float>::process(values, this->image, this->segment(20, 0, 22, 6));
  EXPECT_TRUE(values.empty());
  EXPECT_EQ((FastMean<TypeParam, float>::process(this->image, LineSegment<TypeParam>())), 0);
  // linear interpolation needs two pixels
  const cv::Mat column = this->image.col(2);
  EXPECT_EQ((FastMean<TypeParam, float>::process(column, this->segment(0, 0, 0, 6))), 0);
  const TypeParam nan = std::numeric_limits<TypeParam>::quiet_NaN();
  const auto l = this->segment(2, 1, 6, 1);
  EXPECT_EQ((FastMean<TypeParam, float>::process(this->image, LineSegment<TypeParam>(l, 0, nan))), 0);
}
