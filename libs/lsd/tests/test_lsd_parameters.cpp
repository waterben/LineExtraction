//*****************************************************************************************
/// \copyright (c) 2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_parameters.cpp
/// @brief Tests of the detectors with unusual parameter values and image sizes: a detector refuses a value it cannot
/// work with, and every value it takes gives a result on every image.

#include <lsd/lsd_burns.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_fbw.hpp>
#include <lsd/lsd_hcv.hpp>
#include <opencv2/imgproc.hpp>
#include <utility/value.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

namespace {

using lsfm::Value;

/// Random lines and a circle with noise, so that short and long segments of every direction appear.
cv::Mat scene(int width, int height) {
  cv::RNG rng(5);
  cv::Mat image(height, width, CV_8U, cv::Scalar(60));
  for (int i = 0; i != 12; ++i)
    cv::line(image, {rng.uniform(0, width), rng.uniform(0, height)}, {rng.uniform(0, width), rng.uniform(0, height)},
             cv::Scalar(rng.uniform(0, 255)), rng.uniform(1, 5));
  cv::circle(image, {width / 2, height / 2}, height / 4, cv::Scalar(250), 2);
  cv::Mat noise(image.size(), CV_8U);
  rng.fill(noise, cv::RNG::NORMAL, 10, 8);
  return image + noise;
}

template <class DETECTOR>
void expectNumbers(const DETECTOR& detector, const std::string& where) {
  for (const auto& line : detector.lineSegments()) {
    ASSERT_TRUE(std::isfinite(line.normalX()) && std::isfinite(line.normalY()) && std::isfinite(line.originDist()) &&
                std::isfinite(line.start()) && std::isfinite(line.end()))
        << where;
  }
}

/// Endpoints of all segments, to compare detections.
template <class DETECTOR>
std::vector<double> endpoints(const DETECTOR& detector) {
  std::vector<double> result;
  for (const auto& line : detector.lineSegments()) {
    const auto first = line.startPoint(), last = line.endPoint();
    result.insert(result.end(), {first[0], first[1], last[0], last[1]});
  }
  return result;
}

}  // namespace

template <class DETECTOR>
class LsdParameters : public testing::Test {};
using ParameterDetectors = testing::Types<lsfm::LsdBurns<double>,
                                          lsfm::LsdCC<double>,
                                          lsfm::LsdCP<double>,
                                          lsfm::LsdEL<double>,
                                          lsfm::LsdEP<double>,
                                          lsfm::LsdFBW<double>,
                                          lsfm::LsdHoughP<double>>;
TYPED_TEST_SUITE(LsdParameters, ParameterDetectors);

TYPED_TEST(LsdParameters, EveryAcceptedValueGivesAResult) {
  constexpr double kInfinity = std::numeric_limits<double>::infinity();
  constexpr int kMax = std::numeric_limits<int>::max(), kMin = std::numeric_limits<int>::min();
  const std::vector<Value> floats{-1e9, -1.0, 0.0, 1e-9, 0.01, 1.0, 1e9, kInfinity, std::nan("")};
  const std::vector<Value> ints{kMin, -1, 0, 1, 2, 3, 255, 256, 46341, 65536, kMax};
  const cv::Mat images[] = {scene(80, 60), scene(12, 9)};

  for (const auto& parameter : TypeParam().values()) {
    const bool number = parameter.value.type() == Value::FLOAT || parameter.value.type() == Value::INT;
    if (!number) continue;
    for (const auto& value : parameter.value.type() == Value::FLOAT ? floats : ints) {
      const std::string where = parameter.name + " = " + value.toString();
      TypeParam detector;
      try {
        detector.value(parameter.name, value);
      } catch (const cv::Exception&) {
        // a refused value changes nothing
        EXPECT_EQ(detector.value(parameter.name).toString(), parameter.value.toString()) << where;
        continue;
      }
      for (const auto& image : images) {
        try {
          detector.detect(image);
        } catch (const cv::Exception&) {  // resolutions of the Hough transform depend on the image
          EXPECT_EQ(parameter.name.rfind("hough_", 0), 0U) << where;
        }
        expectNumbers(detector, where);
      }
    }
  }
}

TYPED_TEST(LsdParameters, SmallImagesGiveAResult) {
  for (const int width : {1, 2, 3, 40}) {
    for (const int height : {1, 2, 3, 40}) {
      cv::Mat image;
      // nearest neighbor: OpenCV's linear 8 bit resize reads misaligned, which UBSan reports
      cv::resize(scene(160, 120), image, {width, height}, 0, 0, cv::INTER_NEAREST);
      TypeParam detector;
      detector.detect(image);
      expectNumbers(detector, std::to_string(width) + " x " + std::to_string(height));
    }
  }
}

TYPED_TEST(LsdParameters, WideImagesGiveTheirLines) {
  // row offsets of these widths do not fit 16 bit
  for (const int width : {32767, 70000}) {
    cv::Mat image(24, width, CV_8U, cv::Scalar(0));
    cv::rectangle(image, {200, 10}, {width - 200, 23}, cv::Scalar(200), cv::FILLED);
    TypeParam detector;
    detector.detect(image);
    double length = 0;
    for (const auto& line : detector.lineSegments()) {
      length += line.length();
      for (const auto& point : {line.startPoint(), line.endPoint()}) EXPECT_NEAR(point[1], 16.5, 9);
    }
    EXPECT_GT(length, 0.9 * width) << width;
  }
}

TEST(LsdParameterRanges, LongLinesAreStillSplit) {
  // the squared length of these edges does not fit a 32 bit int
  cv::Mat image(32, 60200, CV_8U, cv::Scalar(0));
  const std::vector<cv::Point> bent{{100, 6}, {30100, 18}, {60100, 6}, {60100, 31}, {100, 31}};
  cv::fillPoly(image, std::vector<std::vector<cv::Point>>{bent}, cv::Scalar(200));
  lsfm::LsdCC<double> detector;
  detector.detect(image);
  EXPECT_FALSE(detector.lineSegments().empty());
  for (const auto& line : detector.lineSegments()) EXPECT_LT(line.length(), 35000);
}

TEST(LsdParameterRanges, ConstructorsRefuseWhatSettersRefuse) {
  EXPECT_THROW(lsfm::LsdCC<double>(0.004, 0.012, 1), cv::Exception);
  EXPECT_THROW(lsfm::LsdCP<double>(0.004, 0.012, 1), cv::Exception);
  EXPECT_THROW(lsfm::LsdBurns<double>(0.004, 0.012, 5, 3), cv::Exception);
  EXPECT_THROW(lsfm::LsdFBW<double>(0.004, 0.012, 0, 91), cv::Exception);
  EXPECT_THROW(lsfm::LsdHoughP<double>(0.004, 0.012, 0), cv::Exception);
}

TEST(LsdParameterRanges, InitializerListKeepsTheOtherDefaults) {
  const lsfm::LsdCP<double> cp({{"edge_min_pixels", 7}});
  EXPECT_EQ(cp.minPixels(), 7);
  EXPECT_EQ(cp.maxGap(), lsfm::LsdCP<double>().maxGap());
  EXPECT_EQ(cp.distance(), lsfm::LsdCP<double>().distance());
}

template <class DETECTOR>
class LsdPatternSplit : public testing::Test {};
using SplitDetectors = testing::Types<lsfm::LsdCP<double>, lsfm::LsdEP<double>>;
TYPED_TEST_SUITE(LsdPatternSplit, SplitDetectors);

TYPED_TEST(LsdPatternSplit, NoAllowedDistanceSplitsButDoesNotCrash) {
  TypeParam coarse, fine;
  fine.value("split_error_distance", 0.0);
  coarse.detect(scene(160, 120));
  fine.detect(scene(160, 120));
  EXPECT_FALSE(coarse.lineSegments().empty());
  EXPECT_FALSE(fine.lineSegments().empty());
  expectNumbers(fine, "distance 0");
}

TEST(LsdFBWParameters, AngleSetLaterCountsLikeOneGivenAtConstruction) {
  const cv::Mat image = scene(160, 120);
  lsfm::LsdFBW<double> usual, changed, given(0.004, 0.012, 0, 8);
  changed.detect(image);
  changed.value("angle_th", 8.0);
  for (auto* detector : {&usual, &changed, &given}) detector->detect(image);
  EXPECT_EQ(endpoints(changed), endpoints(given));
  EXPECT_NE(endpoints(changed), endpoints(usual));
}

TEST(LsdFBWParameters, SizeIsDerivedForEveryImage) {
  lsfm::LsdFBW<double> reused, fresh;
  reused.value("edge_min_pixels", 0);
  fresh.value("edge_min_pixels", 0);
  reused.detect(scene(12, 9));
  EXPECT_EQ(reused.value("edge_min_pixels").getInt(), 0);
  reused.detect(scene(160, 120));
  fresh.detect(scene(160, 120));
  EXPECT_EQ(endpoints(reused), endpoints(fresh));
}

TEST(LsdHoughParameters, AVoteThresholdOfZeroKeepsSingleVotes) {
  // the standard transform keeps a peak with more votes than the threshold, so 0 and 1 differ
  cv::Mat image(40, 40, CV_8U, cv::Scalar(0));
  image.at<uchar>(20, 20) = 200;  // a few edge pixels around one dot
  lsfm::LdHough<double> detector;
  detector.value("hough_rho", 0.3);  // fine enough that the dot's edge pixels vote apart
  detector.value("hough_vote_th", 0);
  detector.detect(image);
  const auto with_zero = detector.lines().size();
  detector.value("hough_vote_th", 1);
  detector.detect(image);
  EXPECT_GT(with_zero, detector.lines().size());
}

TEST(LsdHoughParameters, ResolutionsThatDoNotFitTheImageAreRefused) {
  lsfm::LsdHoughP<double> segments;
  lsfm::LdHough<double> lines;
  const auto refuses = [&](const char* name, double value, const cv::Size& size) {
    const cv::Mat image = scene(size.width, size.height);
    const Value before = segments.value(name);
    segments.value(name, value);
    lines.value(name, value);
    EXPECT_THROW(segments.detect(image), cv::Exception) << name << " = " << value;
    EXPECT_THROW(lines.detect(image), cv::Exception) << name << " = " << value;
    segments.value(name, before);
    lines.value(name, before);
  };
  refuses("hough_theta", 1e-7, {160, 120});
  refuses("hough_rho", 1e-6, {160, 120});
  refuses("hough_rho", 100, {12, 9});
  EXPECT_NO_THROW(segments.detect(scene(160, 120)));
  EXPECT_NO_THROW(lines.detect(scene(160, 120)));
}
