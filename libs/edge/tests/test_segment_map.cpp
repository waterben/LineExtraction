//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_segment_map.cpp
/// @brief Tests of the image that labels each pixel with its edge segment.

#include <edge/segment_map.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <stdexcept>

using lsfm::EdgeSegment;
using lsfm::EdgeSegmentVector;
using lsfm::IndexVector;
using lsfm::segmentMap;

namespace {

/// Width and height of the test images, different so that a swap of the two shows.
constexpr int kCols = 5;
constexpr int kRows = 4;

}  // namespace

TEST(SegmentMap, LabelsEachPixelWithItsSegment) {
  // row 0: pixels 1 to 3; column 4: rows 1 to 3; the diagonal crosses row 0 at pixel 1
  const IndexVector indexes{1, 2, 3, 9, 14, 19, 1, 7, 13};
  const EdgeSegmentVector segments{EdgeSegment(0, 3), EdgeSegment(3, 6, lsfm::ES_REVERSE), EdgeSegment(6, 9)};

  const cv::Mat map = segmentMap(segments, indexes, cv::Size(kCols, kRows));

  ASSERT_EQ(map.type(), CV_32SC1);
  // the last segment wins pixel 1, which it shares with the first one
  const cv::Mat expected = (cv::Mat_<int>(kRows, kCols) << -1, 2, 0, 0, -1,  //
                            -1, -1, 2, -1, 1,                                //
                            -1, -1, -1, 2, 1,                                //
                            -1, -1, -1, -1, 1);
  ASSERT_EQ(map.size(), expected.size());
  EXPECT_EQ(cv::countNonZero(map != expected), 0) << map;
}

TEST(SegmentMap, HasNoLabelWithoutSegments) {
  const cv::Mat map = segmentMap({}, {}, cv::Size(kCols, kRows));
  ASSERT_EQ(map.size(), cv::Size(kCols, kRows));
  EXPECT_EQ(cv::countNonZero(map != -1), 0);

  const cv::Mat none = segmentMap({}, {}, cv::Size());
  EXPECT_TRUE(none.empty());
  EXPECT_EQ(none.type(), CV_32SC1);
}

TEST(SegmentMap, RefusesWhatLiesOutside) {
  const cv::Size size(kCols, kRows);
  const IndexVector indexes{0, static_cast<lsfm::index_type>(kCols) * kRows};
  EXPECT_THROW((void)segmentMap({EdgeSegment(0, 2)}, indexes, size), std::out_of_range);
  EXPECT_THROW((void)segmentMap({EdgeSegment(0, 3)}, indexes, size), std::out_of_range);
}
