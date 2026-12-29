//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_el_variants.cpp
/// @brief Tests of the LsdEL variants with other edge sources than the Sobel gradient.

#include <lsd/lsd_el_variants.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <string>

#ifndef USE_PERIODIC_FFT
#  error "the frequency domain filters of the variants use the periodic FFT"
#endif

namespace {

using Variants = lsfm::ElVariants<double>;

/// A bright square on a dark ground, gray or in color.
cv::Mat square(int type) {
  cv::Mat image(128, 128, type, cv::Scalar::all(40));
  cv::rectangle(image, cv::Rect(32, 32, 64, 64), cv::Scalar::all(210), cv::FILLED);
  return image;
}

/// Whether a segment of at least half a side runs along the given side of the square.
template <class SEGMENTS>
bool follows(const SEGMENTS& segments, bool vertical, double position) {
  for (const auto& segment : segments) {
    const auto first = segment.startPoint(), last = segment.endPoint();
    const int across = vertical ? 0 : 1;
    if (std::abs(first[across] - position) < 3 && std::abs(last[across] - position) < 3 && segment.length() > 32)
      return true;
  }
  return false;
}

}  // namespace

template <class DETECTOR>
class ElVariant : public testing::Test {};
using ElVariantDetectors = testing::Types<Variants::QfstOdd,
                                          Variants::SqOdd,
                                          Variants::SqfOdd,
                                          Variants::SqlgfOdd,
                                          Variants::QfstEven,
                                          Variants::SqEven,
                                          Variants::SqfEven,
                                          Variants::SqlgfEven,
                                          Variants::Pclg,
                                          Variants::Pcsq,
                                          Variants::Pclsq,
                                          Variants::Pclsqf,
                                          Variants::Rmg,
                                          Variants::Rcmg>;
TYPED_TEST_SUITE(ElVariant, ElVariantDetectors);

TYPED_TEST(ElVariant, FindsTheSidesOfASquare) {
  TypeParam detector;
  detector.detect(square(std::is_same_v<TypeParam, Variants::Rcmg> ? CV_8UC3 : CV_8U));

  const auto& segments = detector.lineSegments();
  for (const bool vertical : {true, false}) {
    EXPECT_TRUE(follows(segments, vertical, 31.5)) << (vertical ? "left" : "top");
    EXPECT_TRUE(follows(segments, vertical, 95.5)) << (vertical ? "right" : "bottom");
  }
}

TYPED_TEST(ElVariant, GivesTheResponsesOfAQuadratureFilterAsLayers) {
  TypeParam detector;
  const cv::Mat image = square(std::is_same_v<TypeParam, Variants::Rcmg> ? CV_8UC3 : CV_8U);
  detector.detect(image);

  const bool gradient = std::is_same_v<TypeParam, Variants::Rmg> || std::is_same_v<TypeParam, Variants::Rcmg>;
  for (const std::string name : {"even", "odd", "energy", "phase"}) {
    const auto& entries = detector.imageDataDescriptor();
    const bool listed =
        std::any_of(entries.begin(), entries.end(), [&](const auto& entry) { return entry.name == name; });
    EXPECT_EQ(listed, !gradient) << name;
    const cv::Mat layer = detector.imageData(name);
    EXPECT_EQ(layer.empty(), gradient) << name;
    if (!gradient) {
      EXPECT_EQ(layer.size(), image.size()) << name;
    }
  }
  ASSERT_EQ(detector.imageData().size(), detector.imageDataDescriptor().size());
  if (gradient) return;

  // the phase is that of the two responses
  cv::Mat even, odd, phase;
  detector.imageData("even").convertTo(even, CV_64F);
  detector.imageData("odd").convertTo(odd, CV_64F);
  detector.imageData("phase").convertTo(phase, CV_64F);
  const int row = 48, column = 32;
  EXPECT_NEAR(phase.at<double>(row, column), std::atan2(even.at<double>(row, column), odd.at<double>(row, column)),
              1e-3);
}
