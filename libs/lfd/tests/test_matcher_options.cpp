//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_matcher_options.cpp
/// @brief Unit tests for the options of the matchers and filters, set through their base class.

#include <lfd/GlobalRotationFilter.hpp>
#include <lfd/MotionLineMatcher.hpp>
#include <lfd/StereoLineMatcher.hpp>
#include <lfd/StereoPointMatcher.hpp>

#include <gtest/gtest.h>

#include <string>
#include <vector>

using namespace lsfm;

template <class FT>
class MatcherOptionsTest : public ::testing::Test {
 protected:
  typedef std::vector<LineSegment<FT>> LineVector;
  typedef std::vector<cv::KeyPoint> PointVector;
  typedef FdcGenericLR<FT, LineSegment<FT>, GchGradImgInterpolate<FT>> Creator;

  /// @brief Set an option as a caller that knows only the base class does, and read it back.
  static double set(OptionManager& options, const std::string& name, double value) {
    options.setOption(name, value);
    return options.getOption(name).value;
  }

  static LineSegment<FT> vertical(FT x, FT from, FT to) { return LineSegment<FT>(Vec2<FT>(x, from), Vec2<FT>(x, to)); }
};

typedef ::testing::Types<float, double> FloatTypes;
TYPED_TEST_SUITE(MatcherOptionsTest, FloatTypes);

TYPED_TEST(MatcherOptionsTest, StereoLineFilterAppliesOptions) {
  typedef typename TestFixture::LineVector Lines;
  StereoLineFilter<TypeParam, Lines> filter(100);
  // 30 pixels of disparity, half of the longer line shared
  const Lines left{this->vertical(50, 10, 50)}, right{this->vertical(20, 30, 50)};
  filter.train(left, right);
  const FeatureFilter<TypeParam>& base = filter;
  ASSERT_FALSE(base.filter(0, 0));

  EXPECT_EQ(this->set(filter, "maxDisPx", 29), 29);
  EXPECT_TRUE(base.filter(0, 0));
  EXPECT_EQ(this->set(filter, "maxDisPx", 31), 31);
  EXPECT_FALSE(base.filter(0, 0));

  EXPECT_EQ(this->set(filter, "height", 200), 200);
  EXPECT_EQ(this->set(filter, "angleTh", 3), 3);
  EXPECT_EQ(this->set(filter, "minYOverlap", 0.25), 0.25);

  // a value the constructor rejects changes nothing
  EXPECT_EQ(this->set(filter, "maxDisPx", -1), 31);
  EXPECT_EQ(this->set(filter, "height", -1), 200);
  EXPECT_EQ(this->set(filter, "angleTh", 0), 3);
  EXPECT_EQ(this->set(filter, "minYOverlap", 1.5), 0.25);
}

TYPED_TEST(MatcherOptionsTest, StereoLineFilterAngleReachesTheFilter) {
  typedef typename TestFixture::LineVector Lines;
  StereoLineFilter<TypeParam, Lines> filter(100);
  // about 11 degrees apart
  const Lines left{this->vertical(50, 10, 60)},
      right{LineSegment<TypeParam>(Vec2<TypeParam>(20, 10), Vec2<TypeParam>(30, 60))};
  filter.train(left, right);
  const FeatureFilter<TypeParam>& base = filter;
  ASSERT_FALSE(base.filter(0, 0));
  filter.setOption("angleTh", 5);
  EXPECT_TRUE(base.filter(0, 0));
}

TYPED_TEST(MatcherOptionsTest, LineMatchersApplyOptions) {
  typedef typename TestFixture::LineVector Lines;
  StereoLineMatcher<TypeParam, Lines> stereo;
  EXPECT_EQ(this->set(stereo, "distTh", 12), 12);
  EXPECT_EQ(this->set(stereo, "distTh", -1), 12);
  EXPECT_EQ(this->set(stereo.getMatcher(), "k", 3), 3);

  MotionLineMatcher<TypeParam, Lines, typename TestFixture::Creator> motion;
  EXPECT_EQ(this->set(motion, "distTh", 12), 12);
  // the matcher hands its threshold to the filter, as its constructor does
  EXPECT_EQ(motion.getFilter().getOption("maxPixelDist").value, 12);
  EXPECT_EQ(this->set(motion, "distTh", -1), 12);
  EXPECT_EQ(this->set(motion.getMatcher(), "k", 3), 3);
}

TYPED_TEST(MatcherOptionsTest, PointMatchersApplyOptions) {
  typedef typename TestFixture::PointVector Points;
  StereoPointMatcher<TypeParam, Points> stereo(100, 10000, 5, static_cast<TypeParam>(0.5), 7, 2, 4);
  // what the constructor was given
  EXPECT_EQ(stereo.getOption("distTh").value, 7);
  EXPECT_EQ(stereo.getMatcher().getOption("radius").value, 2);
  EXPECT_EQ(stereo.getMatcher().getOption("k").value, 4);
  EXPECT_EQ(this->set(stereo, "distTh", 12), 12);
  EXPECT_EQ(this->set(stereo, "distTh", -1), 12);

  EXPECT_THROW((StereoPointMatcher<TypeParam, Points>(100, 10000, 5, static_cast<TypeParam>(0.5), -1)), cv::Exception);

  StereoPointFilter<TypeParam, Points> filter(100);
  EXPECT_EQ(this->set(filter, "height", 5), 5);
  EXPECT_EQ(this->set(filter, "height", 0), 5);
}

TYPED_TEST(MatcherOptionsTest, AnUnknownOptionIsIgnored) {
  typedef typename TestFixture::LineVector Lines;
  GlobalRotationFilter<TypeParam, Lines> rotation;
  EXPECT_NO_THROW(rotation.setOption("k", 1));
  EXPECT_TRUE(rotation.getOptions().empty());

  MotionLineFilter<TypeParam, Lines> motion;
  motion.setOption("distTh", 1);
  EXPECT_EQ(motion.getOption("maxPixelDist").value, 200);
}
