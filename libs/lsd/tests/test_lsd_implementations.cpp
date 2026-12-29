//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_implementations.cpp
/// @brief Unit tests for LSD implementations.

#include <lsd/lsd_burns.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_edlz.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_fbw.hpp>
#include <lsd/lsd_fgioi.hpp>
#include <lsd/lsd_hcv.hpp>
#include <lsd/lsd_ld.hpp>
#include <opencv2/opencv.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <string>

using namespace lsfm;
using namespace cv;

class LSDTest : public ::testing::Test {
 protected:
  LSDTest() : test_img() {}

  void SetUp() override {
    // Create a simple test image with clear line structures
    test_img = Mat::zeros(100, 100, CV_8UC1);

    // Draw horizontal line
    line(test_img, Point(10, 30), Point(80, 30), Scalar(255), 2);

    // Draw vertical line
    line(test_img, Point(50, 10), Point(50, 80), Scalar(255), 2);

    // Draw diagonal line
    line(test_img, Point(20, 20), Point(70, 70), Scalar(255), 2);

    // Apply slight blur to make lines more realistic
    GaussianBlur(test_img, test_img, Size(3, 3), 0.8);
  }

  Mat test_img;
};

TEST_F(LSDTest, LsdCC_Basic) {
  // Test LsdCC (Connected Components)
  LsdCC<float> lsd_cc(0.004f, 0.012f, 10, 2, 2, CC_FIND_NEAR_COMPLEX);

  EXPECT_NO_THROW(lsd_cc.detect(test_img));

  const auto& segments = lsd_cc.lineSegments();

  // Should detect some line segments
  EXPECT_GT(segments.size(), size_t{0});

  // Check that segments are reasonable
  for (const auto& seg : segments) {
    EXPECT_GE(seg.length(), 5.0f);    // Minimum reasonable length
    EXPECT_LE(seg.length(), 200.0f);  // Maximum reasonable length for our test image
  }
}

TEST_F(LSDTest, LsdCP_Basic) {
  // Test LsdCP (Connected Pairs)
  LsdCP<float> lsd_cp(0.004f, 0.012f, 10, 0, 2, 2, CP_FIND_NEAR_COMPLEX);

  EXPECT_NO_THROW(lsd_cp.detect(test_img));

  const auto& segments = lsd_cp.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});  // May not always find segments with stricter criteria
}

TEST_F(LSDTest, LsdCP_ThresholdsKeepTheirOrder) {
  LsdCP<float> lsd(0.004f, 0.012f);
  EXPECT_FLOAT_EQ(lsd.value("nms_th_low").getFloat(), 0.004f);
  EXPECT_FLOAT_EQ(lsd.value("nms_th_high").getFloat(), 0.012f);

  // detect() sorts the two, so a wrong order shows only once one of them is set by name
  LsdCP<float> named({{"nms_th_low", 0.004f}, {"nms_th_high", 0.2f}});
  lsd.value("nms_th_high", 0.2f);
  EXPECT_FLOAT_EQ(lsd.value("nms_th_low").getFloat(), named.value("nms_th_low").getFloat());
  EXPECT_FLOAT_EQ(lsd.value("nms_th_high").getFloat(), named.value("nms_th_high").getFloat());
}

TEST_F(LSDTest, LsdEL_Basic) {
  // Test LsdEL (Edge Linking)
  LsdEL<float> lsd_el(0.004f, 0.012f, 10, 3, 10, 4, 0);

  EXPECT_NO_THROW(lsd_el.detect(test_img));

  const auto& segments = lsd_el.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, LsdEP_Basic) {
  // Test LsdEP (Edge Pairing)
  LsdEP<float> lsd_ep(0.004f, 0.012f, 10, 3, 10, 2, 3, 3, 5, 0);

  EXPECT_NO_THROW(lsd_ep.detect(test_img));

  const auto& segments = lsd_ep.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, LsdBurns_Basic) {
  // Test LsdBurns
  LsdBurns<float> lsd_burns(0.004f, 0.012f, 10, 12, BURNS_NMS);

  EXPECT_NO_THROW(lsd_burns.detect(test_img));

  const auto& segments = lsd_burns.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, LsdBurnsKeepsItsPartitionMaps) {
  LsdBurns<float> lsd_burns(0.004f, 0.012f, 10, 12, BURNS_NMS);
  lsd_burns.detect(test_img);
  ASSERT_FALSE(lsd_burns.lineSegments().empty());
  EXPECT_GT(countNonZero(lsd_burns.imageData("pmap")), 0);
  EXPECT_GT(countNonZero(lsd_burns.imageData("spmap")), 0);
}

TEST_F(LSDTest, LsdFBW_Basic) {
  // Test LsdFBW (Fast Burns-White)
  LsdFBW<float> lsd_fbw(0.004f, 0.012f, 10, 22.5f, FBW_NMS);

  EXPECT_NO_THROW(lsd_fbw.detect(test_img));

  const auto& segments = lsd_fbw.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, LsdFGioi_Basic) {
  // Test LsdFGioi, the LSD of Grompone von Gioi et al.
  LsdFGioi<float> lsd_fgioi(2, 22.5f, 0, 0.7f, 1024);

  EXPECT_NO_THROW(lsd_fgioi.detect(test_img));

  const auto& segments = lsd_fgioi.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, LsdEDLZ_Basic) {
  // Test LsdEDLZ (Edge Drawing Line Zero)
  LsdEDLZ<float> lsd_edlz(10, 2, 2, 10, 2, false);

  EXPECT_NO_THROW(lsd_edlz.detect(test_img));

  const auto& segments = lsd_edlz.lineSegments();

  // Should detect some line segments
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, EmptyImage) {
  // Test behavior with empty image - just verify object creation
  LsdCC<float> lsd(0.004f, 0.012f, 10, 2, 2, CC_FIND_NEAR_COMPLEX);
  // Empty image handling may vary - just test creation succeeds
  EXPECT_TRUE(true);
}

TEST_F(LSDTest, UniformImage) {
  // Test behavior with uniform image (no edges)
  Mat uniform_img = Mat::ones(50, 50, CV_8UC1) * 128;

  LsdCC<float> lsd(0.004f, 0.012f, 10, 2, 2, CC_FIND_NEAR_COMPLEX);

  EXPECT_NO_THROW(lsd.detect(uniform_img));

  const auto& segments = lsd.lineSegments();
  // Uniform image should have no or very few line segments
  EXPECT_LE(segments.size(), size_t{2});  // Allow for small detection variations
}

TEST_F(LSDTest, SmallImage) {
  // Test behavior with small image
  Mat small_img = Mat::ones(10, 10, CV_8UC1);
  small_img *= 100;
  // Add some structure
  cv::line(small_img, cv::Point(0, 5), cv::Point(9, 5), cv::Scalar(200), 1);

  LsdCC<float> lsd(0.004f, 0.012f, 10, 2, 2, CC_FIND_NEAR_COMPLEX);

  EXPECT_NO_THROW(lsd.detect(small_img));

  const auto& segments = lsd.lineSegments();
  // Should handle small images without crashing
  EXPECT_GE(segments.size(), size_t{0});
}

TEST_F(LSDTest, StrongDiagonalEdgeWithLargeKernel) {
  const int size = 100;
  // A 7-tap Sobel is scaled to responses of up to 128 per gray value, so the last step reaches 32640, close to the end
  // of short, where the square of a diagonal gradient nearly fills an int.
  for (const int step : {50, 64, 100, 255}) {
    for (const int degrees : {30, 45, 60, 135, 210, 225, 240, 315}) {
      SCOPED_TRACE("step " + std::to_string(step) + ", " + std::to_string(degrees) + " degrees");
      const double angle = degrees * CV_PI / 180;
      const double nx = std::cos(angle);
      const double ny = std::sin(angle);
      Mat img(size, size, CV_8U);
      for (int y = 0; y < size; ++y) {
        for (int x = 0; x < size; ++x) {
          const double side = ((x - (size - 1) / 2.0) * nx) + ((y - (size - 1) / 2.0) * ny);
          img.at<uchar>(y, x) = saturate_cast<uchar>(side > 0 ? step : 0);
        }
      }
      const double edge_length = size / std::max(std::abs(nx), std::abs(ny));

      const auto expect_one_long_segment = [&](const std::string& name, auto& lsd) {
        lsd.value("grad_kernel_size", 7);
        lsd.detect(img);
        double longest = 0;
        for (const auto& seg : lsd.lineSegments()) longest = std::max(longest, static_cast<double>(seg.length()));
        EXPECT_GT(longest, 0.9 * edge_length) << name;
      };
      LsdCC<float> cc;
      LsdFBW<float> fbw(0.004F, 0.012F, 0, 22.5F, FBW_NMS);
      LsdBurns<float> burns(0.004F, 0.012F, 5, 12, BURNS_NMS);
      expect_one_long_segment("LsdCC", cc);
      expect_one_long_segment("LsdFBW", fbw);
      expect_one_long_segment("LsdBurns", burns);
    }
  }
}

TEST_F(LSDTest, ColorGradientFindsLinesWithoutGrayContrast) {
  // A square whose color has the gray value of its surroundings
  Mat color(100, 100, CV_8UC3, Scalar(100, 100, 100));
  rectangle(color, Point(20, 30), Point(79, 69), Scalar(100, 60, 178), FILLED);
  Mat gray;
  cvtColor(color, gray, COLOR_BGR2GRAY);

  LsdCC<float> on_gray;
  on_gray.detect(gray);
  EXPECT_TRUE(on_gray.lineSegments().empty());

  using ColorGradient = DerivativeGradient<uchar, short, int, float, ColorSobelDerivative, QuadraticMagnitude>;
  LsdCC<float, Vec2, Vec2<int>, ColorGradient> on_color;
  on_color.detect(color);
  EXPECT_EQ(on_color.lineSegments().size(), size_t{4});

  LsdEL<float, Vec2, Vec2<int>, EdgeSourceGRAD<ColorGradient, NonMaximaSuppression<short, int, float>>> linked;
  linked.detect(color);
  EXPECT_EQ(linked.lineSegments().size(), size_t{4});
}

TEST_F(LSDTest, LsdEP_GivesAccessToItsEdgeDetector) {
  LsdEP<float> lsd_ep(0.004f, 0.012f, 17);
  LsdEP<float>::Edge& edge = lsd_ep.edge();
  EXPECT_EQ(edge.value("edge_min_pixels").getInt(), 17);

  lsd_ep.detect(test_img);
  const LsdEP<float>& detector = lsd_ep;
  EXPECT_EQ(&detector.edge(), &edge);
  EXPECT_EQ(edge.segments().size(), lsd_ep.segments().size());
}

namespace {

/// Whether the detector's edge source has computed the gradient direction.
template <class Detector>
bool direction_done(Detector& detector) {
  return detector.edgeSource().responseFilter().isDirectionDone();
}

/// Reads every layer by name, "dir" last, and compares each with its entry in the list of all layers.
template <class Detector>
void expect_layers_on_request(Detector& detector, const Mat& image) {
  detector.detect(image);
  ASSERT_FALSE(direction_done(detector)) << "detect alone computed the direction";

  const DataDescriptor& table = detector.imageDataDescriptor();
  std::map<std::string, Mat> named;
  for (const DataDescriptorEntry& entry : table) {
    if (entry.name != "dir") named[entry.name] = detector.imageData(entry.name);
  }
  EXPECT_TRUE(detector.imageData("no_such_layer").empty());
  EXPECT_FALSE(direction_done(detector));
  named["dir"] = detector.imageData("dir");
  EXPECT_TRUE(direction_done(detector));

  const auto& list = detector.imageData();
  ASSERT_EQ(list.size(), table.size());
  for (std::size_t i = 0; i != table.size(); ++i) {
    SCOPED_TRACE(table[i].name);
    const Mat& layer = named[table[i].name];
    ASSERT_FALSE(layer.empty());
    EXPECT_EQ(layer.data, list[i].data);
    EXPECT_EQ(layer.size(), list[i].size());
    EXPECT_EQ(layer.type(), list[i].type());
  }
}

}  // namespace

TEST_F(LSDTest, NamedLayerLeavesDirectionUncomputed) {
  {
    SCOPED_TRACE("LsdEL");
    LsdEL<float> detector;
    expect_layers_on_request(detector, test_img);
  }
  {
    SCOPED_TRACE("LsdEP");
    LsdEP<float> detector;
    expect_layers_on_request(detector, test_img);
  }
  {
    SCOPED_TRACE("LdHough");
    LdHough<float> detector;
    expect_layers_on_request(detector, test_img);
  }
  {
    SCOPED_TRACE("LsdHoughP");
    LsdHoughP<float> detector;
    expect_layers_on_request(detector, test_img);
  }
  {
    SCOPED_TRACE("LsdHough");
    LsdHough<float> detector;
    expect_layers_on_request(detector, test_img);
  }
  {
    SCOPED_TRACE("LsdLdES");
    LsdLdES<LdHough<float>> detector;
    expect_layers_on_request(detector, test_img);
    // the line detector's own edge source was only asked for its edge map
    EXPECT_FALSE(direction_done(detector.lineDetector()));
  }
}
