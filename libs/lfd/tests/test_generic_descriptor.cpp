//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_generic_descriptor.cpp
/// @brief Unit tests for the sampling helpers of the generic descriptor.

#include <lfd/GenericDescriptor.hpp>
#include <lfd/LRDescriptor.hpp>
#include <lfd/MotionDescriptor.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

using namespace lsfm;

namespace {

/// @brief A plane a * x + b * y + c, which linear interpolation reproduces at every position.
struct Plane {
  double a, b, c;

  double at(double x, double y) const { return a * x + b * y + c; }

  cv::Mat image() const {
    cv::Mat m(64, 64, CV_64F);
    for (int y = 0; y < m.rows; ++y) {
      for (int x = 0; x < m.cols; ++x) m.at<double>(y, x) = at(x, y);
    }
    return m;
  }
};

/// @brief The positions a helper reads in one band, from the end points alone.
std::vector<cv::Point2d> bandPositions(const cv::Point2d& from, const cv::Point2d& to, double offset) {
  const double length = std::hypot(to.x - from.x, to.y - from.y);
  const cv::Point2d along((to.x - from.x) / length, (to.y - from.y) / length);
  const cv::Point2d across(-along.y, along.x);
  const int count = static_cast<int>(length);
  std::vector<cv::Point2d> ret;
  for (int i = 0; i != count; ++i) {
    ret.push_back((from + to) / 2 + along * (i - (count - 1) / 2.0) + across * offset);
  }
  return ret;
}

/// @brief Mean and deviation of a band, both weighted by the number of bands as the descriptor stores them.
struct Band {
  double mean, deviation;

  Band(const std::vector<double>& values, int bands) : mean(0), deviation(0) {
    const double n = static_cast<double>(values.size()) * bands;
    double squares = 0;
    for (double v : values) {
      mean += v / n;
      squares += v * v / n;
    }
    deviation = std::sqrt(squares - mean * mean);
  }
};

typedef LinearInterpolator<double, double> Linear;

// a slanted segment, 25 pixels long
const cv::Point2d kFrom(20, 15), kTo(40, 30);

LineSegment<double> slanted() {
  return LineSegment<double>(Vec2<double>(kFrom.x, kFrom.y), Vec2<double>(kTo.x, kTo.y));
}

}  // namespace

TEST(GenericDescriptorTest, ImageMatchesDirectSums) {
  typedef GchImgInterpolate<double, 5, 2, Linear> Helper;
  ASSERT_EQ(Helper::numBands, 3);
  ASSERT_EQ(Helper::dscSize, 6);

  const Plane plane{1.5, -0.5, 100};
  const cv::Mat img = plane.image();
  std::vector<double> dsc(static_cast<size_t>(Helper::dscSize));
  Helper::create(&img, slanted(), dsc.data(), -2);

  for (int band = 0; band != Helper::numBands; ++band) {
    std::vector<double> values;
    for (const auto& p : bandPositions(kFrom, kTo, -2 + 2 * band)) values.push_back(plane.at(p.x, p.y));
    const Band expected(values, Helper::numBands);
    const size_t i = static_cast<size_t>(band);
    EXPECT_NEAR(dsc[i], expected.mean, 1e-9);
    EXPECT_NEAR(dsc[i + 3], expected.deviation, 1e-9);
  }
}

TEST(GenericDescriptorTest, GradientMatchesDirectSums) {
  typedef GchGradInterpolate<double, 3, 2, RotationAlign<double>, Linear> Helper;
  ASSERT_EQ(Helper::numBands, 2);
  ASSERT_EQ(Helper::dscSize, 16);

  // both components change their sign along the segment
  const Plane gx{2, 0, -60}, gy{0, 1, -20};
  const cv::Mat data[] = {gx.image(), gy.image()};
  std::vector<double> dsc(static_cast<size_t>(Helper::dscSize));
  Helper::create(data, slanted(), dsc.data());

  // unit vectors along the segment and across it
  const cv::Point2d along(0.8, 0.6), across(-0.6, 0.8);
  for (int band = 0; band != Helper::numBands; ++band) {
    std::vector<double> parts[4];
    for (const auto& p : bandPositions(kFrom, kTo, -1 + 2 * band)) {
      const cv::Point2d g(gx.at(p.x, p.y), gy.at(p.x, p.y));
      parts[0].push_back(std::max(g.dot(along), 0.0));
      parts[1].push_back(std::max(-g.dot(along), 0.0));
      parts[2].push_back(std::max(g.dot(across), 0.0));
      parts[3].push_back(std::max(-g.dot(across), 0.0));
    }
    for (int part = 0; part != 4; ++part) {
      const Band expected(parts[part], Helper::numBands);
      const size_t i = static_cast<size_t>(band) * 8 + static_cast<size_t>(part);
      EXPECT_GT(expected.mean, 0) << part;
      EXPECT_NEAR(dsc[i], expected.mean, 1e-9) << part;
      EXPECT_NEAR(dsc[i + 4], expected.deviation, 1e-9) << part;
    }
  }
}

TEST(GenericDescriptorTest, CreatorsUseTheirDefaultHelpers) {
  cv::Mat img(32, 32, CV_8U, cv::Scalar(40)), gx(32, 32, CV_16S, cv::Scalar(30)), gy(32, 32, CV_16S, cv::Scalar(-20));
  const LineSegment<float> line(Vec2<float>(5, 10), Vec2<float>(25, 10));

  // two bands: each holds half of the mean
  auto fromImage = createGenericFdc<float>(img);
  cv::Mat dsc;
  fromImage->create(line, dsc);
  ASSERT_EQ(dsc.cols, 4);
  EXPECT_NEAR(dsc.at<float>(0, 0), 20, 1e-4);
  EXPECT_NEAR(dsc.at<float>(0, 2), 20, 1e-4);

  auto fromGradient = createGenericFdc<float>(gx, gy);
  GenericDescritpor<float, 16> object;
  fromGradient->create(line, object);
  EXPECT_NEAR(object.data[0], 15, 1e-4);
  EXPECT_NEAR(object.data[1], 0, 1e-4);
  EXPECT_NEAR(object.data[2], 0, 1e-4);
  EXPECT_NEAR(object.data[3], 10, 1e-4);
}

TEST(GenericDescriptorTest, OneBandOfEqualValuesHasNoDeviation) {
  typedef GchImgInterpolate<float, 1, 2, FastRoundNearestInterpolator<float, float>> ImageHelper;
  typedef GchGradInterpolate<float, 1, 2, NoAlign<float>, FastRoundNearestInterpolator<float, float>> GradientHelper;
  typedef FastRoundNearestInterpolator<float, float> Nearest;
  typedef GchGradImgInterpolate<float, 1, 2, NoAlign<float>, Nearest, Nearest> CombinedHelper;
  ASSERT_EQ(ImageHelper::numBands, 1);

  for (float value : {0.1f, 0.7f, 33.3f, 254.9f}) {
    const cv::Mat img(8, 128, CV_32F, cv::Scalar(value));
    const cv::Mat gradient[] = {img, img, img};
    for (int length = 1; length != 100; ++length) {
      const LineSegment<float> line(Vec2<float>(4, 4), Vec2<float>(4 + static_cast<float>(length), 4));
      float dsc[10];
      ImageHelper::create(&img, line, dsc);
      EXPECT_NEAR(dsc[1], 0, value * 1e-2f) << value << " " << length;
      GradientHelper::create(gradient, line, dsc);
      EXPECT_NEAR(dsc[4], 0, value * 1e-2f) << value << " " << length;
      CombinedHelper::create(gradient, line, dsc);
      for (int i = 5; i != 9; ++i) EXPECT_NEAR(dsc[i], 0, value * 1e-2f) << value << " " << length;
      EXPECT_NEAR(dsc[9], 0, value * 2e-2f) << value << " " << length;
    }
  }
}

TEST(GenericDescriptorTest, CopiesValues) {
  const float a[] = {1, 2, 3}, b[] = {1, 4, 3};
  const GenericDescritpor<float, 3> lhs(a), rhs(b);
  EXPECT_FLOAT_EQ(lhs.data[2], 3);
  EXPECT_FLOAT_EQ(lhs.distance(rhs), 2);
}

TEST(LRDescriptorTest, CopiesValues) {
  const float a[] = {1, 2, 3, 4}, b[] = {1, 4, 3, 7};
  const LRDescritpor<float, 2> lhs(a), rhs(b);
  EXPECT_FLOAT_EQ(lhs.data[3], 4);
  // the product of the halves' distances
  EXPECT_FLOAT_EQ(lhs.distance(rhs), 6);
}

TEST(LRDescriptorTest, CreatorUsesItsDefaultHelper) {
  // dark above the segment, bright below it
  cv::Mat img(32, 32, CV_8U, cv::Scalar(40));
  img.rowRange(11, 32).setTo(200);
  const LineSegment<float> line(Vec2<float>(5, 10), Vec2<float>(25, 10));

  cv::Mat dsc;
  createGenericLRFdc<float>(img)->create(line, dsc);
  ASSERT_EQ(dsc.cols, 8);
  // two bands on each side, each holding half of the side's mean
  EXPECT_NEAR(dsc.at<float>(0, 0), 100, 1e-3);
  EXPECT_NEAR(dsc.at<float>(0, 1), 100, 1e-3);
  EXPECT_NEAR(dsc.at<float>(0, 4), 20, 1e-3);
  EXPECT_NEAR(dsc.at<float>(0, 5), 20, 1e-3);
}

TEST(MotionDescriptorTest, DistancesOfMidpoints) {
  MotionDescritpor<double> lhs, rhs;
  rhs.midPoint = Vec2<double>(3, 4);
  EXPECT_DOUBLE_EQ(lhs.distance(rhs), 25);
  EXPECT_DOUBLE_EQ(MotionDescritpor<double>::distance(lhs, rhs), 5);
}
