//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_support.cpp
/// @brief Tests of the support points and edge chains that detectors derived from LsdExt give.

#include <edge/edge_segment.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstddef>
#include <vector>

namespace {

constexpr std::size_t kMinPixels = 10;

/// LsdCP that joins its patterns instead of splitting them.
struct MergingLsdCP : lsfm::LsdCP<double> {
  MergingLsdCP() { flags(lsfm::CP_MERGE); }
};

/// A bright, turned rectangle and a bright disk, whose outline is split into many segments, some of them short.
cv::Mat shapes() {
  cv::Mat image(200, 260, CV_8U, cv::Scalar(60));
  const std::vector<cv::Point> corners{{30, 40}, {110, 20}, {130, 100}, {50, 120}};
  cv::fillConvexPoly(image, corners, cv::Scalar(180));
  cv::circle(image, {190, 130}, 45, cv::Scalar(180), cv::FILLED);
  cv::GaussianBlur(image, image, {0, 0}, 0.8);
  return image;
}

bool contains(const lsfm::EdgeSegment& chain, const lsfm::EdgeSegment& support) {
  return chain.begin() <= support.begin() && support.end() <= chain.end();
}

}  // namespace

template <class DETECTOR>
class LsdSupport : public testing::Test {
 protected:
  DETECTOR detector{};
};
using SupportDetectors =
    testing::Types<lsfm::LsdCC<double>, lsfm::LsdCP<double>, MergingLsdCP, lsfm::LsdEL<double>, lsfm::LsdEP<double>>;
TYPED_TEST_SUITE(LsdSupport, SupportDetectors);

TYPED_TEST(LsdSupport, IsEmptyWithoutADetection) {
  EXPECT_TRUE(this->detector.lineSupportSegments().empty());
  EXPECT_TRUE(this->detector.segments().empty());
  EXPECT_TRUE(this->detector.points().empty());
}

TYPED_TEST(LsdSupport, EverySegmentRunsFromTheFirstToTheLastOfItsSupport) {
  // the second detection must leave nothing of the first
  this->detector.detect(shapes().t());
  this->detector.detect(shapes());
  const auto& segments = this->detector.lineSegments();
  const auto& supports = this->detector.lineSupportSegments();
  const auto& points = this->detector.points();
  ASSERT_GE(segments.size(), 8U);
  ASSERT_EQ(supports.size(), segments.size());
  for (std::size_t i = 0; i != segments.size(); ++i) {
    ASSERT_LT(supports[i].begin(), supports[i].end());
    ASSERT_LE(supports[i].end(), points.size());
    const auto &first = points[supports[i].first()], &last = points[supports[i].last()];
    EXPECT_NEAR(segments[i].project(first[0], first[1]), segments[i].start(), 1e-9);
    EXPECT_NEAR(segments[i].project(last[0], last[1]), segments[i].end(), 1e-9);
  }
}

TYPED_TEST(LsdSupport, SegmentsAreSplitFromChains) {
  this->detector.detect(shapes());
  const auto& supports = this->detector.lineSupportSegments();
  const lsfm::EdgeSegmentVector chains = this->detector.segments();
  std::vector<std::size_t> pieces;
  for (const auto& chain : chains) {
    ASSERT_LT(chain.begin(), chain.end());
    ASSERT_LE(chain.end(), this->detector.points().size());
    pieces.push_back(static_cast<std::size_t>(
        std::count_if(supports.begin(), supports.end(), [&](const auto& s) { return contains(chain, s); })));
  }
  for (const auto& support : supports)
    EXPECT_EQ(std::count_if(chains.begin(), chains.end(), [&](const auto& c) { return contains(c, support); }), 1);
  ASSERT_FALSE(pieces.empty());
  EXPECT_GE(*std::max_element(pieces.begin(), pieces.end()), 4U) << "an outline is one chain of several segments";
}

template <class DETECTOR>
class LsdLineData : public LsdSupport<DETECTOR> {};
using LineDataDetectors = testing::Types<lsfm::LsdCC<double>, lsfm::LsdCP<double>, MergingLsdCP>;
TYPED_TEST_SUITE(LsdLineData, LineDataDetectors);

TYPED_TEST(LsdLineData, AgreesWithTheSupport) {
  this->detector.detect(shapes());
  const auto& data = this->detector.lineDataSegments();
  const auto& supports = this->detector.lineSupportSegments();
  ASSERT_EQ(data.size(), supports.size());
  for (std::size_t i = 0; i != data.size(); ++i) {
    EXPECT_EQ(data[i].begpos(), supports[i].begin());
    EXPECT_EQ(data[i].endpos(), supports[i].end());
    EXPECT_GE(supports[i].size(), kMinPixels);
  }
  EXPECT_EQ(this->detector.indexes().size(), this->detector.points().size());
}

template <class DETECTOR>
class LsdDirection : public LsdSupport<DETECTOR> {};
using DirectedDetectors =
    testing::Types<lsfm::LsdCC<double>, lsfm::LsdCP<double>, MergingLsdCP, lsfm::LsdEL<double>, lsfm::LsdEP<double>>;
TYPED_TEST_SUITE(LsdDirection, DirectedDetectors);

TYPED_TEST(LsdDirection, RunsWithTheBrightSideOnTheLeft) {
  this->detector.detect(shapes());
  const auto& points = this->detector.points();
  // the shapes are bright, so their middle lies on the bright side of each of their edges
  std::size_t left = 0;
  for (const auto& support : this->detector.lineSupportSegments()) {
    const auto &from = points[support.first()], &to = points[support.last()];
    const bool disk = from[0] > 135;
    const double x = disk ? 190 : 80, y = disk ? 130 : 70;
    if ((y - from[1]) * (to[0] - from[0]) - (x - from[0]) * (to[1] - from[1]) < 0) ++left;
  }
  EXPECT_EQ(left, this->detector.lineSupportSegments().size());
}
