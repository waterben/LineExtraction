//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_line_matching.cpp
/// @brief Tests for the free line matching functions, the keypoint tools and the OpenCV LBD descriptor.

#include <lfd/FeatureDescriptorOpenCVLBD.hpp>
#include <lfd/FeatureTools.hpp>
#include <lfd/lineMatching.hpp>

#include <gtest/gtest.h>

// the headers above leave these names to the program
typedef int FT;
struct Mat {};
struct KeyLine {};

namespace {

typedef lsfm::LineSegment<float> Segment;
static_assert(sizeof(FT) == sizeof(int) && sizeof(Mat) == sizeof(KeyLine));

struct Candidate {
  int queryIdx;
  int matchIdx;
};

// a bright square, whose sides give the lines something to describe
cv::Mat squareImage() {
  cv::Mat img(100, 120, CV_8U, cv::Scalar(20));
  img(cv::Rect(30, 25, 60, 50)).setTo(200);
  return img;
}

std::vector<Segment> squareSides() {
  return {Segment(lsfm::Vec2f(30, 25), lsfm::Vec2f(90, 25)), Segment(lsfm::Vec2f(90, 25), lsfm::Vec2f(90, 75)),
          Segment(lsfm::Vec2f(90, 75), lsfm::Vec2f(30, 75))};
}

}  // namespace

TEST(LineMatchingTest, ConvertsSegmentsToKeyLinesAndBack) {
  const std::vector<Segment> lines = squareSides();
  const std::vector<cv::line_descriptor::KeyLine> keyLines = lsfm::lineSegment2KeyLine(lines, squareImage(), 0);
  ASSERT_EQ(keyLines.size(), 3U);
  EXPECT_EQ(keyLines[1].class_id, 1);
  EXPECT_FLOAT_EQ(keyLines[1].startPointX, 90);
  EXPECT_FLOAT_EQ(keyLines[1].endPointY, 75);
  EXPECT_FLOAT_EQ(keyLines[1].lineLength, 50);
  EXPECT_EQ(keyLines[1].numOfPixels, 50);
  EXPECT_FLOAT_EQ(keyLines[1].response, 50.0F / 120.0F);

  const std::vector<Segment> back = lsfm::keyLine2LineSegment<float>(keyLines);
  ASSERT_EQ(back.size(), 3U);
  EXPECT_NEAR(back[0].startPoint().x(), 30, 1e-4);
  EXPECT_NEAR(back[0].endPoint().x(), 90, 1e-4);
}

TEST(LineMatchingTest, KeepsMatchesThatPassTheFilter) {
  const std::vector<cv::DMatch> matches{{0, 1, 0.5F}, {1, 0, 0.25F}, {2, 1, 0.125F}};
  const std::vector<Candidate> pairs{{0, 1}, {2, 1}, {1, 1}};
  const std::vector<cv::DMatch> listed = lsfm::postfilterStereoMatches(matches, pairs, 3, 2);
  ASSERT_EQ(listed.size(), 2U);
  EXPECT_EQ(listed[0].queryIdx, 0);
  EXPECT_EQ(listed[1].queryIdx, 2);

  struct Shorter {
    static bool filter(const Segment& l, const Segment& r) { return l.length() < r.length(); }
  };
  std::vector<cv::DMatch> rejected;
  const std::vector<Segment> lines = squareSides();
  const std::vector<cv::DMatch> kept = lsfm::postfilterStereoMatches(matches, Shorter(), lines, lines, rejected);
  EXPECT_EQ(kept.size(), 2U);
  ASSERT_EQ(rejected.size(), 1U);
  EXPECT_EQ(rejected[0].queryIdx, 1);
  EXPECT_EQ(lsfm::postfilterStereoMatches(matches, Shorter(), lines, lines).size(), 2U);
}

TEST(LineMatchingTest, MatchesAnImageWithItself) {
  const cv::Mat img = squareImage();
  const std::vector<Segment> lines = squareSides();
  const std::vector<cv::DMatch> matches = lsfm::matchingLRcheck(img, img, lines, lines);
  ASSERT_FALSE(matches.empty());
  for (const cv::DMatch& m : matches) EXPECT_EQ(m.distance, 0);
  EXPECT_FALSE(lsfm::lineMatchingLsdAndCV(img, img, lines, lines).empty());
}

TEST(LineMatchingTest, MatchesOnlyThePairsOfTheMask) {
  // descriptor i of the second set differs from descriptor j of the first one in 8 * |i - j| bits
  cv::Mat first(3, 32, CV_8U, cv::Scalar(0));
  first.row(1).colRange(0, 1).setTo(255);
  first.row(2).colRange(0, 2).setTo(255);
  const cv::Mat second = first.clone();
  cv::Mat mask(3, 3, CV_8U, cv::Scalar(1));
  mask.at<uchar>(0, 0) = 0;
  mask.row(2).setTo(0);
  const std::vector<cv::DMatch> matches = lsfm::lineMatchingLsdAndCV(first, second, mask);
  ASSERT_EQ(matches.size(), 2U);
  EXPECT_EQ(matches[0].queryIdx, 0);
  EXPECT_EQ(matches[0].trainIdx, 1);
  EXPECT_EQ(matches[0].distance, 8);
  EXPECT_EQ(matches[1].queryIdx, 1);
  EXPECT_EQ(matches[1].trainIdx, 1);
  EXPECT_EQ(matches[1].distance, 0);
  EXPECT_THROW(lsfm::lineMatchingLsdAndCV(first, second, mask.col(0)), cv::Exception);
}

TEST(LineMatchingTest, PassesTheMaskOfTheLinesOn) {
  const cv::Mat img = squareImage();
  const std::vector<Segment> lines = squareSides();
  cv::Mat mask = cv::Mat::zeros(3, 3, CV_8U);
  mask.at<uchar>(1, 1) = 1;
  const std::vector<cv::DMatch> matches = lsfm::lineMatchingLsdAndCV(img, img, lines, lines, mask);
  ASSERT_EQ(matches.size(), 1U);
  EXPECT_EQ(matches[0].queryIdx, 1);
  EXPECT_EQ(matches[0].trainIdx, 1);
}

TEST(LineMatchingTest, DrawsBothImagesSideBySide) {
  const cv::Mat img = squareImage();
  const std::vector<cv::line_descriptor::KeyLine> lines = lsfm::lineSegment2KeyLine(squareSides(), img, 0);
  const cv::Mat drawn =
      lsfm::drawKeyLineMatches<float, cv::DMatch>(img, lines, img, lines, {cv::DMatch(1, 1, 0.0F)}, {7, 8, 9}, true);
  EXPECT_EQ(drawn.size(), cv::Size(240, 100));
  EXPECT_EQ(drawn.type(), CV_8UC3);
  EXPECT_EQ(drawn.at<cv::Vec3b>(2, 2), cv::Vec3b(20, 20, 20));
  EXPECT_NE(drawn.at<cv::Vec3b>(50, 90), cv::Vec3b(200, 200, 200));
}

TEST(FdcOpenCVLBDTest, DescribesTheLinesOfTheImageInTheMap) {
  lsfm::FdcOpenCVLBD<float> creator(lsfm::MatMap{{"img", squareImage()}});
  std::vector<lsfm::FdOpenCVLBD<float>> all;
  creator.createAll(squareSides(), all);
  ASSERT_EQ(all.size(), 3U);
  lsfm::FdOpenCVLBD<float> one;
  creator.create(squareSides()[0], one);
  ASSERT_EQ(one.data.cols, 32);
  EXPECT_EQ(one.distance(all[0]), 0);
}

TEST(FeatureToolsTest, KeepsTheStrongestKeypointsOfEveryBin) {
  std::vector<cv::KeyPoint> points{{cv::Point2f(1, 1), 1.0F, -1.0F, 0.25F},
                                   {cv::Point2f(2, 2), 1.0F, -1.0F, 0.75F},
                                   {cv::Point2f(3, 3), 1.0F, -1.0F, 0.5F},
                                   {cv::Point2f(99, 49), 1.0F, -1.0F, 0.125F}};
  std::vector<cv::KeyPoint> best;
  lsfm::getBestKeypointsInBins<float>(best, points, 100, 50, 2, 2, 2, false);
  ASSERT_EQ(best.size(), 3U);
  EXPECT_FLOAT_EQ(best[0].response, 0.75F);
  EXPECT_FLOAT_EQ(best[1].response, 0.5F);
  EXPECT_FLOAT_EQ(best[2].response, 0.125F);
}

TEST(FeatureToolsTest, DropsKeypointsWithoutACandidate) {
  std::vector<int> left{10, 11, 12}, right{20, 21};
  std::vector<Candidate> candidates{{2, 1}, {0, 1}};
  lsfm::filterCandidateKeypoints(left, right, candidates, std::vector<int>{1, 0, 1}, std::vector<int>{0, 2});
  EXPECT_EQ(left, (std::vector<int>{10, 12}));
  EXPECT_EQ(right, (std::vector<int>{21}));
  EXPECT_EQ(candidates[0].queryIdx, 1);
  EXPECT_EQ(candidates[0].matchIdx, 0);
  EXPECT_EQ(candidates[1].queryIdx, 0);
}
