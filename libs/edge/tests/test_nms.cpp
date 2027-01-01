//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_nms.cpp
/// @brief Unit tests for non-maximum suppression.

#include <edge/nms.hpp>
#include <imgproc/derivative_gradient.hpp>
#include <opencv2/opencv.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

using namespace lsfm;
using namespace cv;

namespace {

/// @brief Gradient, magnitude and direction maps of one synthetic image, for every kind of process call.
struct SuppressionInput {
  Mat gx{};
  Mat gy{};
  Mat mag{};
  Mat dir{};  // 0 or pi/2, valid in a full and in a signed range
};

/// @brief What one process call reported.
struct Suppression {
  std::string call{};
  Mat dmap{};
  IndexVector seeds{};
  float mag_max{0};
};

// Ridges along column 0, row 0 and column 3. Those along column 0 and row 0 are the strongest, so a
// suppression that reaches the outermost pixels reports other edges and another maximum.
SuppressionInput border_ridges(int rows, int cols) {
  SuppressionInput in;
  in.gx = Mat::zeros(rows, cols, CV_32F);
  in.gy = Mat::zeros(rows, cols, CV_32F);
  in.mag = Mat::zeros(rows, cols, CV_32F);
  in.dir = Mat::zeros(rows, cols, CV_32F);
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) {
      const bool across_rows = y < 2 && x >= 2;  // the gradient points down there, else to the right
      float mag = x == 3 ? 6.F : 1.F;
      if (across_rows) mag = y == 0 ? 8.F : 4.F;
      if (x < 2) mag = x == 0 ? 9.F : 5.F;
      in.mag.at<float>(y, x) = mag;
      (across_rows ? in.gy : in.gx).at<float>(y, x) = mag;
      in.dir.at<float>(y, x) = across_rows ? static_cast<float>(CV_PI / 2) : 0.F;
    }
  }
  return in;
}

/// @brief Run every process overload of a suppression, the direction ones with both kinds of range.
template <class Nms>
std::vector<Suppression> suppress_all(const SuppressionInput& in, int border) {
  const float low = 2.F;
  const float high = 3.F;
  const Mat low_map(in.mag.size(), CV_32F, Scalar(low));
  const Mat high_map(in.mag.size(), CV_32F, Scalar(high));
  const auto pi = static_cast<float>(CV_PI);

  std::vector<Suppression> results;
  const auto run = [&results](const std::string& call, const auto& suppress) {
    // stale content, which the call has to replace
    Suppression result{call, Mat(2, 2, CV_8S, Scalar(5)), IndexVector{1, 2}, 0.F};
    result.mag_max = suppress(result.seeds, result.dmap);
    results.push_back(result);
  };
  run("gradient, scalar thresholds", [&](IndexVector& seeds, Mat& dmap) {
    return Nms::process(in.gx, in.gy, in.mag, low, high, seeds, dmap, border);
  });
  run("gradient, threshold maps", [&](IndexVector& seeds, Mat& dmap) {
    return Nms::process(in.gx, in.gy, in.mag, low_map, high_map, seeds, dmap, border);
  });
  run("full range direction, scalar thresholds", [&](IndexVector& seeds, Mat& dmap) {
    return Nms::process(in.dir, in.mag, low, high, 0.F, 2 * pi, seeds, dmap, border);
  });
  run("full range direction, threshold maps", [&](IndexVector& seeds, Mat& dmap) {
    return Nms::process(in.dir, in.mag, low_map, high_map, 0.F, 2 * pi, seeds, dmap, border);
  });
  run("signed range direction, scalar thresholds", [&](IndexVector& seeds, Mat& dmap) {
    return Nms::process(in.dir, in.mag, low, high, -pi, pi, seeds, dmap, border);
  });
  run("signed range direction, threshold maps", [&](IndexVector& seeds, Mat& dmap) {
    return Nms::process(in.dir, in.mag, low_map, high_map, -pi, pi, seeds, dmap, border);
  });
  return results;
}

template <class Nms>
void expect_borders_below_one_act_as_one() {
  const SuppressionInput in = border_ridges(6, 7);
  const std::vector<Suppression> expected = suppress_all<Nms>(in, 1);
  for (const int border : {0, -3, std::numeric_limits<int>::min()}) {
    const std::vector<Suppression> actual = suppress_all<Nms>(in, border);
    ASSERT_EQ(actual.size(), expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
      SCOPED_TRACE(expected[i].call + ", border " + std::to_string(border));
      EXPECT_FALSE(expected[i].seeds.empty());
      EXPECT_EQ(actual[i].mag_max, expected[i].mag_max);
      EXPECT_EQ(actual[i].seeds, expected[i].seeds);
      ASSERT_EQ(actual[i].dmap.size(), expected[i].dmap.size());
      EXPECT_EQ(countNonZero(actual[i].dmap != expected[i].dmap), 0);
    }
  }
}

template <class Nms>
void expect_covering_borders_find_nothing() {
  for (const Size size : {Size(7, 5), Size(8, 6), Size(5, 7), Size(6, 8)}) {
    const SuppressionInput in = border_ridges(size.height, size.width);
    const int shorter = std::min(size.width, size.height);
    const int longer = std::max(size.width, size.height);
    // half of the shorter side (rounded up), more than half, the whole side, and beyond the image
    for (const int border :
         {(shorter + 1) / 2, shorter - 1, shorter, longer, longer + 3, std::numeric_limits<int>::max()}) {
      for (const Suppression& result : suppress_all<Nms>(in, border)) {
        SCOPED_TRACE(result.call + ", " + std::to_string(size.height) + "x" + std::to_string(size.width) + ", border " +
                     std::to_string(border));
        EXPECT_EQ(result.mag_max, 0.F);
        EXPECT_TRUE(result.seeds.empty());
        ASSERT_EQ(result.dmap.size(), size);
        ASSERT_EQ(result.dmap.type(), CV_8SC1);
        EXPECT_EQ(countNonZero(result.dmap != -1), 0);
      }
    }
  }
}

using Fast8 = FastNMS8<float, float, float>;
using Fast4 = FastNMS4<float, float, float>;
using Precise = PreciseNMS<float, float, false, float>;

/// @brief Gradients with the larger component at the edge of the old 32 bit comparison and at the ends of
/// short, every 15 degrees.
std::vector<Point_<short>> strong_gradients() {
  std::vector<Point_<short>> gradients;
  for (const double size : {27145.0, 27146.0, 30000.0, 32767.0, 32768.0}) {
    for (int degrees = 0; degrees < 360; degrees += 15) {
      const double angle = degrees * CV_PI / 180;
      const double scale = size / std::max(std::abs(std::cos(angle)), std::abs(std::sin(angle)));
      // 32768 becomes 32767, -32768 stays
      gradients.emplace_back(saturate_cast<short>(std::round(scale * std::cos(angle))),
                             saturate_cast<short>(std::round(scale * std::sin(angle))));
    }
  }
  return gradients;
}

/// @brief Directions two process calls report for one ridge pixel with the given gradient.
///
/// The pixel is the only one of the image with a magnitude, so it survives whichever neighbors its direction
/// picks.
///
/// @return Direction with scalar thresholds and with threshold maps.
template <class Nms, class MT>
std::pair<int, int> ridge_directions(const Point_<short>& gradient) {
  const Mat gx(3, 3, CV_16S, Scalar(gradient.x));
  const Mat gy(3, 3, CV_16S, Scalar(gradient.y));
  Mat mag = Mat::zeros(3, 3, DataType<MT>::type);
  mag.at<MT>(1, 1) = 10;
  const Mat low_map(mag.size(), mag.type(), Scalar(1));
  const Mat high_map(mag.size(), mag.type(), Scalar(2));

  IndexVector seeds;
  Mat dmap;
  const auto direction = [&dmap]() {
    Mat wide;
    dmap.convertTo(wide, CV_32S);
    return wide.at<int>(1, 1);
  };
  Nms::process(gx, gy, mag, MT{1}, MT{2}, seeds, dmap, 1);
  EXPECT_EQ(seeds, IndexVector{4});
  const int scalar = direction();

  Nms::process(gx, gy, mag, low_map, high_map, seeds, dmap, 1);
  EXPECT_EQ(seeds, IndexVector{4});
  return {scalar, direction()};
}

/// @brief Compare the directions of an int magnitude with those of a double one, which cannot overflow.
template <class IntNms, class DoubleNms>
void expect_strong_responses_keep_their_direction() {
  for (const Point_<short>& gradient : strong_gradients()) {
    SCOPED_TRACE(gradient);
    const std::pair<int, int> expected = ridge_directions<DoubleNms, double>(gradient);
    const std::pair<int, int> actual = ridge_directions<IntNms, int>(gradient);
    EXPECT_NE(expected.first, -1);
    EXPECT_EQ(actual.first, expected.first) << "scalar thresholds";
    EXPECT_EQ(actual.second, expected.second) << "threshold maps";
  }
}

}  // namespace

class NMSTest : public ::testing::Test {
 protected:
  NMSTest() : test_img(), horizontal_edge_img(), gradient() {}

  void SetUp() override {
    // Create test images with synthetic edges

    // Vertical edge at column 3
    test_img = Mat::zeros(8, 8, CV_8UC1);
    for (int y = 0; y < test_img.rows; ++y) {
      test_img.at<uchar>(y, 2) = 50;
      test_img.at<uchar>(y, 3) = 200;
      test_img.at<uchar>(y, 4) = 50;
    }

    // Horizontal edge at row 3
    horizontal_edge_img = Mat::zeros(8, 8, CV_8UC1);
    for (int x = 0; x < horizontal_edge_img.cols; ++x) {
      horizontal_edge_img.at<uchar>(2, x) = 50;
      horizontal_edge_img.at<uchar>(3, x) = 200;
      horizontal_edge_img.at<uchar>(4, x) = 50;
    }

    // Initialize gradient calculator with float types
    gradient = std::make_unique<DerivativeGradient<uchar, float, float, float>>();
  }

  Mat test_img;
  Mat horizontal_edge_img;
  std::unique_ptr<DerivativeGradient<uchar, float, float, float>> gradient;
};

TEST_F(NMSTest, VerticalEdgeDetection) {
  // Calculate gradient
  gradient->process(test_img);

  // Create NMS with float template arguments
  NonMaximaSuppression<float, float, float, FastNMS8<float, float, float>> nms;
  nms.threshold(0.05, 0.1);  // Use relative thresholds (5% and 10% of max magnitude)

  // Process NMS
  nms.process(*gradient);

  const cv::Mat& edges = nms.directionMap();

  // Check that we found edges
  EXPECT_FALSE(edges.empty());
  EXPECT_EQ(edges.size(), test_img.size());

  // The vertical edge transitions should be detected at columns 2 and 4 (not at the peak at column 3)
  bool edge_found = false;
  for (int y = 1; y < edges.rows - 1; ++y) {
    // Check column 2 or column 4 for edge transitions
    if (edges.at<char>(y, 2) >= 0 || edges.at<char>(y, 4) >= 0) {
      edge_found = true;
      break;
    }
  }
  EXPECT_TRUE(edge_found);
}

TEST_F(NMSTest, HorizontalEdgeDetection) {
  // Calculate gradient
  gradient->process(horizontal_edge_img);

  // Create NMS with float template arguments
  NonMaximaSuppression<float, float, float, FastNMS8<float, float, float>> nms;
  nms.threshold(0.05, 0.1);  // Use relative thresholds (5% and 10% of max magnitude)

  // Process NMS
  nms.process(*gradient);

  const cv::Mat& edges = nms.directionMap();

  // Check that we found edges
  EXPECT_FALSE(edges.empty());

  // The horizontal edge transitions should be detected at rows 2 and 4 (not at the peak at row 3)
  bool edge_found = false;
  for (int x = 1; x < edges.cols - 1; ++x) {
    // Check row 2 or row 4 for edge transitions
    if (edges.at<char>(2, x) >= 0 || edges.at<char>(4, x) >= 0) {
      edge_found = true;
      break;
    }
  }
  EXPECT_TRUE(edge_found);
}

TEST_F(NMSTest, ThresholdSettings) {
  // Calculate gradient
  gradient->process(test_img);

  // Create NMS with high thresholds - using float template arguments
  NonMaximaSuppression<float, float, float, FastNMS8<float, float, float>> nms;
  nms.threshold(500.0f, 600.0f);

  // Process NMS - should find no edges due to high threshold
  nms.process(*gradient);

  const IndexVector& seeds = nms.seeds();

  // Should find no seeds with very high threshold
  EXPECT_TRUE(seeds.empty());
}

TEST_F(NMSTest, EdgeIndex) {
  // Calculate gradient
  gradient->process(test_img);

  NonMaximaSuppression<float, float, float, FastNMS8<float, float, float>> nms;
  nms.threshold(0.005, 0.015);  // Use relative thresholds to detect edges in test image

  // Process NMS
  nms.process(*gradient);

  const IndexVector& seeds = nms.seeds();

  // Edge detection may or may not find seeds depending on algorithm parameters
  // The important thing is that it runs without error and produces valid results
  EXPECT_TRUE(seeds.size() > 0U);  // Should be a valid vector (always true, but tests access)

  // If there are seeds, validate they're in bounds
  for (const auto& seed : seeds) {
    EXPECT_LT(seed, test_img.rows * test_img.cols);
  }
}

TEST_F(NMSTest, EmptyImage) {
  Mat empty_img = Mat::zeros(5, 5, CV_8UC1);

  DerivativeGradient<uchar, float, float, float> empty_gradient;
  empty_gradient.process(empty_img);

  NonMaximaSuppression<float, float, float, FastNMS8<float, float, float>> nms;
  EXPECT_NO_THROW(nms.process(empty_gradient));
}

TEST_F(NMSTest, UniformImage) {
  Mat uniform_img = Mat::ones(8, 8, CV_8UC1) * 128;

  gradient->process(uniform_img);

  NonMaximaSuppression<float, float, float, FastNMS8<float, float, float>> nms;
  nms.threshold(10.0f, 20.0f);

  // Process NMS
  nms.process(*gradient);

  const IndexVector& seeds = nms.seeds();

  // Uniform image should have no edges
  EXPECT_TRUE(seeds.empty());
}

TEST_F(NMSTest, BorderBelowOneActsAsOne) {
  {
    SCOPED_TRACE("FastNMS8");
    expect_borders_below_one_act_as_one<Fast8>();
  }
  {
    SCOPED_TRACE("FastNMS4");
    expect_borders_below_one_act_as_one<Fast4>();
  }
  {
    SCOPED_TRACE("PreciseNMS");
    expect_borders_below_one_act_as_one<Precise>();
  }
}

TEST_F(NMSTest, BorderCoveringTheImageFindsNothing) {
  {
    SCOPED_TRACE("FastNMS8");
    expect_covering_borders_find_nothing<Fast8>();
  }
  {
    SCOPED_TRACE("FastNMS4");
    expect_covering_borders_find_nothing<Fast4>();
  }
  {
    SCOPED_TRACE("PreciseNMS");
    expect_covering_borders_find_nothing<Precise>();
  }
}

TEST_F(NMSTest, StrongResponsesKeepTheirDirection) {
  {
    SCOPED_TRACE("FastNMS8");
    expect_strong_responses_keep_their_direction<FastNMS8<short, int, float>, FastNMS8<short, double, double>>();
  }
  {
    SCOPED_TRACE("FastNMS4");
    expect_strong_responses_keep_their_direction<FastNMS4<short, int, float>, FastNMS4<short, double, double>>();
  }
}

TEST_F(NMSTest, SaturatedDiagonalPlateauHasOneEdge) {
  // A plateau three pixels wide across a diagonal, as responses cut off at the limits of short give it.
  const auto edges_of = [](short response, auto suppression) {
    const int size = 9;
    Mat gx = Mat::zeros(size, size, CV_16S);
    Mat mag = Mat::zeros(size, size, CV_32S);
    for (const int offset : {0, 1, 2}) {
      const int i = 3 + offset;
      gx.at<short>(i, i) = response;
      mag.at<int>(i, i) = 1000;
    }
    IndexVector seeds;
    Mat dmap;
    decltype(suppression)::process(gx, gx, mag, 10, 20, seeds, dmap);
    EXPECT_EQ(countNonZero(dmap >= 0), static_cast<int>(seeds.size()));
    return seeds;
  };
  const IndexVector first{3 * 9 + 3};
  for (const short limit : {std::numeric_limits<short>::max(), std::numeric_limits<short>::min()}) {
    EXPECT_EQ(edges_of(limit, FastNMS8<short, int, float>()), first);
    EXPECT_EQ(edges_of(limit, FastNMS4<short, int, float>()), first);
  }
  // without saturation a tie on a diagonal is no maximum
  EXPECT_TRUE(edges_of(32766, FastNMS8<short, int, float>()).empty());
  EXPECT_TRUE(edges_of(32766, FastNMS4<short, int, float>()).empty());
}

TEST_F(NMSTest, LargeSobelKeepsDiagonalEdges) {
  const int size = 80;
  const double center = (size - 1) / 2.0;
  for (const int taps : {3, 7, 11}) {
    DerivativeGradient<uchar, short, int, float, SobelDerivative, QuadraticMagnitude> grad;
    grad.value("grad_kernel_size", taps);
    for (int degrees = 0; degrees < 360; degrees += 15) {
      // black to white across a line through the center, gray where the line cuts a pixel
      const double angle = degrees * CV_PI / 180;
      const double nx = std::cos(angle);
      const double ny = std::sin(angle);
      Mat image(size, size, CV_8U);
      for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
          const double distance = (x - center) * nx + (y - center) * ny;
          image.at<uchar>(y, x) = saturate_cast<uchar>((distance + 0.5) * 255);
        }
      }
      grad.process(image);

      const int quantized = ((degrees + 22) / 45 + 2) % 8;
      const bool steep = std::abs(nx) >= std::abs(ny);  // the line passes every row
      for (const bool from_direction : {false, true}) {
        SCOPED_TRACE(std::to_string(taps) + " taps, " + std::to_string(degrees) + " degrees, " +
                     (from_direction ? "from the direction" : "from the gradient"));
        NonMaximaSuppression<short, int, float> nms(0.1, 0.3);
        nms.process(grad, from_direction);
        int broken = 0;
        int misplaced = 0;
        int turned = 0;
        for (int i = 15; i < size - 15; ++i) {
          int found = 0;
          for (int j = 0; j < size; ++j) {
            const int x = steep ? j : i;
            const int y = steep ? i : j;
            const schar direction = nms.directionMap().at<schar>(y, x);
            if (direction < 0) continue;
            ++found;
            if (std::abs((x - center) * nx + (y - center) * ny) > 1) ++misplaced;
            if (direction != quantized) ++turned;
          }
          if (found == 0) ++broken;
        }
        EXPECT_EQ(broken, 0);
        EXPECT_EQ(misplaced, 0);
        EXPECT_EQ(turned, 0);
      }
    }
  }
}

// Linking and pattern detectors size their direction tables with NUM_DIR, so it has to cover every index map() gives.
TEST(NmsDirectionTest, DirectionCountCoversEveryIndex) {
  EXPECT_EQ((lsfm::EMap8<float>::NUM_DIR), 8);
  EXPECT_EQ((lsfm::PreciseNMS<float, float, false, float>::NUM_DIR), 8);
  int largest = 0;
  for (int i = 0; i < 360; ++i) {
    const float angle = static_cast<float>(i) * 3.14159265f / 180.f;
    char dir = 0;
    lsfm::EMap8<float>::map(dir, std::cos(angle), std::sin(angle));
    largest = std::max(largest, static_cast<int>(dir));
  }
  EXPECT_EQ(largest + 1, lsfm::EMap8<float>::NUM_DIR);
}

// A suppression that was assigned from a temporary reads and sets its own settings.
TEST(NonMaximaSuppressionSettings, AnAssignedSuppressionSetsItsOwnThresholds) {
  NonMaximaSuppression<short, int, double> nms;
  nms = NonMaximaSuppression<short, int, double>(0.1, 0.2);
  EXPECT_DOUBLE_EQ(nms.value("nms_th_low").getDouble(), 0.1);
  nms.value("nms_th_low", Value(0.05));
  EXPECT_DOUBLE_EQ(nms.thresholdLow(), 0.05);
  EXPECT_DOUBLE_EQ(nms.thresholdHigh(), 0.2);
}
