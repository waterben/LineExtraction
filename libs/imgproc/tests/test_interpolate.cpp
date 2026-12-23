//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_interpolate.cpp
/// @brief Unit tests for interpolation routines.

#include <imgproc/interpolate.hpp>
#include <opencv2/opencv.hpp>

#include <gtest/gtest.h>

using namespace lsfm;
using namespace cv;

class InterpolateTest : public ::testing::Test {
 protected:
  InterpolateTest() : test_img(), gradient(), peak() {}

  void SetUp() override {
    // Create test image
    test_img = Mat::zeros(5, 5, CV_32F);
    for (int y = 0; y < 5; ++y) {
      for (int x = 0; x < 5; ++x) {
        test_img.at<float>(y, x) = static_cast<float>(y * 5 + x);
      }
    }

    // Create a simple 2x2 gradient for interpolation tests
    gradient = Mat::zeros(2, 2, CV_32F);
    gradient.at<float>(0, 0) = 0.0f;
    gradient.at<float>(0, 1) = 10.0f;
    gradient.at<float>(1, 0) = 1.0f;
    gradient.at<float>(1, 1) = 11.0f;

    // Create a peak for sub-pixel maximum testing
    peak = Mat::zeros(3, 3, CV_32F);
    peak.at<float>(0, 0) = 1.0f;
    peak.at<float>(0, 1) = 2.0f;
    peak.at<float>(0, 2) = 1.0f;
    peak.at<float>(1, 0) = 2.0f;
    peak.at<float>(1, 1) = 5.0f;
    peak.at<float>(1, 2) = 2.0f;
    peak.at<float>(2, 0) = 1.0f;
    peak.at<float>(2, 1) = 2.0f;
    peak.at<float>(2, 2) = 1.0f;

    // Create test data array
    for (int i = 0; i < 10; ++i) {
      test_data[i] = static_cast<float>(i) * 2.0f;
    }
  }

  Mat test_img, gradient, peak;
  float test_data[10];
};

TEST_F(InterpolateTest, ReadValXInBounds) {
  // Test reading values within bounds
  EXPECT_EQ(readValX(test_data, 10, 0), 0.0f);
  EXPECT_EQ(readValX(test_data, 10, 5), 10.0f);
  EXPECT_EQ(readValX(test_data, 10, 9), 18.0f);
}

TEST_F(InterpolateTest, ReadValXOutOfBounds) {
  // Test reading values out of bounds with border replicate
  EXPECT_EQ(readValX(test_data, 10, -1), 0.0f);   // Should clamp to first element
  EXPECT_EQ(readValX(test_data, 10, 10), 18.0f);  // Should clamp to last element
  EXPECT_EQ(readValX(test_data, 10, 15), 18.0f);  // Should clamp to last element
}

TEST_F(InterpolateTest, ReadValXWithBorderConstant) {
  float border_val = -1.0f;
  EXPECT_EQ(readValX(test_data, 10, -1, BORDER_CONSTANT, border_val), border_val);
  EXPECT_EQ(readValX(test_data, 10, 10, BORDER_CONSTANT, border_val), border_val);
}

TEST_F(InterpolateTest, ReadValMatInBounds) {
  // Test reading values within bounds from Mat
  EXPECT_EQ(readVal<float>(test_img, 0, 0), 0.0f);
  EXPECT_EQ(readVal<float>(test_img, 2, 3), 13.0f);  // 2*5 + 3
  EXPECT_EQ(readVal<float>(test_img, 4, 4), 24.0f);  // 4*5 + 4
}

TEST_F(InterpolateTest, ReadValMatOutOfBounds) {
  // Test reading values out of bounds with border replicate
  EXPECT_EQ(readVal<float>(test_img, -1, 0), 0.0f);  // Should clamp to (0,0)
  EXPECT_EQ(readVal<float>(test_img, 0, -1), 0.0f);  // Should clamp to (0,0)
  EXPECT_EQ(readVal<float>(test_img, 5, 4), 24.0f);  // Should clamp to (4,4)
  EXPECT_EQ(readVal<float>(test_img, 4, 5), 24.0f);  // Should clamp to (4,4)
}

TEST_F(InterpolateTest, ReadValMatWithBorderConstant) {
  float border_val = -99.0f;
  EXPECT_EQ(readVal<float>(test_img, -1, 0, BORDER_CONSTANT, border_val), border_val);
  EXPECT_EQ(readVal<float>(test_img, 0, -1, BORDER_CONSTANT, border_val), border_val);
  EXPECT_EQ(readVal<float>(test_img, 5, 4, BORDER_CONSTANT, border_val), border_val);
}

TEST_F(InterpolateTest, BilinearInterpolation) {
  // Test bilinear interpolation using LinearInterpolator
  typedef LinearInterpolator<float, float> LinearInterp;

  // Test exact pixel values
  EXPECT_FLOAT_EQ(LinearInterp::get(gradient, 0.0f, 0.0f), 0.0f);
  EXPECT_FLOAT_EQ(LinearInterp::get(gradient, 1.0f, 1.0f), 11.0f);

  // Test interpolation between pixels
  EXPECT_NEAR(LinearInterp::get(gradient, 0.5f, 0.0f), 5.0f, 1e-6);  // Between 0 and 10
  EXPECT_NEAR(LinearInterp::get(gradient, 0.0f, 0.5f), 0.5f, 1e-6);  // Between 0 and 1
  EXPECT_NEAR(LinearInterp::get(gradient, 0.5f, 0.5f), 5.5f, 1e-6);  // Center interpolation
}

TEST_F(InterpolateTest, InterpolatorTypes) {
  // Test different interpolator types
  typedef NearestInterpolator<float, float> NearestInterp;
  typedef LinearInterpolator<float, float> LinearInterp;
  typedef CubicInterpolator<float, float> CubicInterp;

  // Test that all interpolators work
  EXPECT_NO_THROW(NearestInterp::get(peak, 1.0f, 1.0f));
  EXPECT_NO_THROW(LinearInterp::get(peak, 1.0f, 1.0f));
  EXPECT_NO_THROW(CubicInterp::get(peak, 1.0f, 1.0f));

  // Values should be reasonable
  float nearest_val = NearestInterp::get(peak, 1.0f, 1.0f);
  float linear_val = LinearInterp::get(peak, 1.0f, 1.0f);
  float cubic_val = CubicInterp::get(peak, 1.0f, 1.0f);

  EXPECT_FLOAT_EQ(nearest_val, 5.0f);  // Exact pixel value
  EXPECT_FLOAT_EQ(linear_val, 5.0f);   // Exact pixel value
  EXPECT_NEAR(cubic_val, 5.0f, 1.0f);  // Should be close
}

TEST_F(InterpolateTest, BorderHandling) {
  typedef LinearInterpolator<float, float> LinearInterp;

  // Test border handling with different border types
  EXPECT_NO_THROW(LinearInterp::get(gradient, -0.5f, -0.5f, cv::BORDER_CONSTANT, 0.0f));
  EXPECT_NO_THROW(LinearInterp::get(gradient, 2.5f, 2.5f, cv::BORDER_REPLICATE));

  // Test with fixed border interpolator - may throw for out of bounds access
  typedef FixedBorderInterpolator<LinearInterpolator<float, float>, cv::BORDER_CONSTANT, 42> FixedBorder;
  // Test that we can at least create and use the interpolator within bounds
  float result = 0.0f;
  EXPECT_NO_THROW(result = FixedBorder::get(gradient, 0.5f, 0.5f));
  EXPECT_GT(result, 0.0f);
}

// An image of one value inside a larger one of another, so that a read outside it shows.
class InterpolateBorderTest : public ::testing::Test {
 protected:
  InterpolateBorderTest() : outer(Mat(8, 8, CV_32F, Scalar(1000))), image(outer(Rect(2, 2, 4, 4))) {
    for (int y = 0; y < image.rows; ++y) {
      for (int x = 0; x < image.cols; ++x) image.at<float>(y, x) = static_cast<float>(y * 10 + x);
    }
  }

  Mat outer, image;
};

TEST_F(InterpolateBorderTest, LinearReadsBorderRows) {
  typedef LinearInterpolator<float, float> Linear;

  // the row is a whole number, the column is not
  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, -1.0f), 1.5f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, 4.0f), 31.5f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, 3.0f), 31.5f);

  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, -1.0f, cv::BORDER_REPLICATE), 1.5f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, 4.0f, cv::BORDER_CONSTANT, 7.0f), 7.0f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, -1.0f, cv::BORDER_REPLICATE, cv::BORDER_CONSTANT, 5.0f, 7.0f), 7.0f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.5f, 4.0f, cv::BORDER_CONSTANT, cv::BORDER_REPLICATE, 5.0f, 7.0f), 31.5f);
}

TEST_F(InterpolateBorderTest, WholePositionsFollowTheBorderRule) {
  typedef LinearInterpolator<float, float> Linear;
  typedef CubicInterpolator<float, float> Cubic;

  EXPECT_FLOAT_EQ(Linear::get(image, 1.0f, 4.0f, cv::BORDER_CONSTANT, 7.0f), 7.0f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.0f, 4.0f, cv::BORDER_REPLICATE, cv::BORDER_CONSTANT, 5.0f, 7.0f), 7.0f);
  EXPECT_FLOAT_EQ(Cubic::get(image, 1.0f, 4.0f, cv::BORDER_CONSTANT, 7.0f), 7.0f);
  EXPECT_FLOAT_EQ(Cubic::get(image, 1.0f, 4.0f, cv::BORDER_REPLICATE, cv::BORDER_CONSTANT, 5.0f, 7.0f), 7.0f);
  EXPECT_FLOAT_EQ(Cubic::get(image, 1.0f, 2.0f, cv::BORDER_CONSTANT, 7.0f), 21.0f);
}

TEST_F(InterpolateBorderTest, JustOutsideTheImage) {
  typedef LinearInterpolator<float, float> Linear;
  typedef CubicInterpolator<float, float> Cubic;
  typedef NearestInterpolator<float, float> Nearest;
  typedef FastRoundNearestInterpolator<float, float> FastRound;

  // a replicated border is constant across the edge, so nothing is extrapolated
  EXPECT_FLOAT_EQ(Linear::get(image, -0.25f, 2.0f), 20.0f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.0f, -0.25f), 1.0f);
  EXPECT_FLOAT_EQ(Linear::get(image, -0.25f, -0.75f), 0.0f);

  // a constant border is mixed with the first pixel by distance
  EXPECT_FLOAT_EQ(Linear::get(image, -0.25f, 2.0f, cv::BORDER_CONSTANT, 100.0f), 40.0f);
  EXPECT_FLOAT_EQ(Linear::get(image, 1.0f, -0.25f, cv::BORDER_CONSTANT, 100.0f), 25.75f);
  EXPECT_FLOAT_EQ(Linear::get(image, -0.25f, 2.0f, cv::BORDER_CONSTANT, cv::BORDER_REPLICATE, 100.0f, 0.0f), 40.0f);

  const float values[] = {10, 20, 30, 40};
  EXPECT_FLOAT_EQ(Linear::getX(values, 4, -0.25f), 10.0f);
  EXPECT_FLOAT_EQ(Linear::getX(values, 4, -0.25f, cv::BORDER_CONSTANT, 50.0f), 20.0f);
  // two columns, two rows
  EXPECT_FLOAT_EQ(Linear::getY(values, 2, 2, -0.25f), 10.0f);
  EXPECT_FLOAT_EQ(Linear::getY(values, 2, 2, -0.25f, cv::BORDER_CONSTANT, 50.0f), 20.0f);

  // the cubic one meets the border's pixels at whole positions, from both sides
  EXPECT_NEAR(Cubic::get(image, -0.999f, 2.0f, cv::BORDER_CONSTANT, 100.0f), 100.0f, 0.2f);
  EXPECT_NEAR(Cubic::get(image, -0.001f, 2.0f, cv::BORDER_CONSTANT, 100.0f), 20.0f, 0.2f);

  // the pixel before -0.25 and the one nearest to -0.75 is the border
  EXPECT_FLOAT_EQ(Nearest::get(image, -0.25f, 2.0f, cv::BORDER_CONSTANT, 100.0f), 100.0f);
  EXPECT_FLOAT_EQ(FastRound::get(image, -0.75f, 2.0f, cv::BORDER_CONSTANT, 100.0f), 100.0f);
  EXPECT_FLOAT_EQ(FastRound::get(image, -0.25f, 2.0f, cv::BORDER_CONSTANT, 100.0f), 20.0f);
}

TEST_F(InterpolateBorderTest, FixedBordersReachTheInterpolator) {
  typedef LinearInterpolator<float, float> Linear;
  typedef CubicInterpolator<float, float> Cubic;
  typedef FixedBorderInterpolator<Cubic, cv::BORDER_REPLICATE> Replicate;
  typedef FixedBorderInterpolator<Linear, cv::BORDER_CONSTANT, 7> Constant;
  typedef Fixed2BorderInterpolator<Linear, cv::BORDER_REPLICATE, cv::BORDER_CONSTANT, 5, 7> Separate;

  EXPECT_FLOAT_EQ(Replicate::get(image, 1.0f, -1.0f), 1.0f);
  EXPECT_FLOAT_EQ(Constant::get(image, 1.5f, 4.0f), 7.0f);
  EXPECT_FLOAT_EQ(Constant::get(image, Vec2<float>(1.5f, 4.0f)), 7.0f);
  EXPECT_FLOAT_EQ(Separate::get(image, 4.0f, 1.0f), 13.0f);
  EXPECT_FLOAT_EQ(Separate::get(image, Vec2<float>(1.0f, 4.0f)), 7.0f);

  // two columns, two rows
  const float values[] = {10, 20, 30, 40};
  EXPECT_FLOAT_EQ(Constant::getY(values, 2, 2, 1.5f), 18.5f);
  EXPECT_FLOAT_EQ(Separate::getY(values, 2, 2, 1.5f), 18.5f);
  EXPECT_FLOAT_EQ(Separate::getX(values, 4, 3.5f), 40.0f);
}

TEST(InterpolateRowTest, LinearFollowsTheBorderRule) {
  typedef LinearInterpolator<float, float> Linear;
  const float values[] = {10, 20, 30, 40};

  EXPECT_FLOAT_EQ(Linear::getX(values, 4, 1.5f, cv::BORDER_CONSTANT, 0), 25.0f);
  EXPECT_FLOAT_EQ(Linear::getX(values, 4, 3.5f, cv::BORDER_CONSTANT, 0), 20.0f);
  // two columns, two rows
  EXPECT_FLOAT_EQ(Linear::getY(values, 2, 2, 0.5f, cv::BORDER_CONSTANT, 0), 20.0f);
  EXPECT_FLOAT_EQ(Linear::getY(values, 2, 2, 1.5f, cv::BORDER_CONSTANT, 0), 15.0f);
}
