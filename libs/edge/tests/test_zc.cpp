//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_zc.cpp
/// @brief Unit tests for zero-crossing detection.

#include <edge/zc.hpp>
#include <imgproc/laplace.hpp>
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

using Fast = FastZC<float, float, float>;
using Precise = PreciseZC<float, float, float>;
using PreciseCubic = PreciseZC<float, float, float, NCC_BASIC, EZCMap8, CubicInterpolator>;

/// @brief What one process call reported.
struct Crossings {
  std::string call{};
  Mat dmap{};
  IndexVector seeds{};
};

/// @brief Run one of the process overloads of a detector that take the Laplacian only.
template <class LT = short>
Crossings crossings_of(
    const std::string& call, const Mat& laplacian, bool threshold_maps, LT low = LT{10}, LT high = LT{20}) {
  using Detector = FastZC<LT, LT, float>;
  Crossings result{call, Mat(), IndexVector()};
  if (threshold_maps) {
    const Mat low_map(laplacian.size(), cv::DataType<LT>::type, Scalar(low));
    const Mat high_map(laplacian.size(), cv::DataType<LT>::type, Scalar(high));
    Detector::process(laplacian, low_map, high_map, result.seeds, result.dmap);
  } else {
    Detector::process(laplacian, low, high, result.seeds, result.dmap);
  }
  return result;
}

/// @brief A Laplacian whose columns are `before` up to the column `zero`, then `zeros` columns of zero, then `after`.
Mat column_step(short before, short after, int zeros) {
  const int zero = 4;
  Mat laplacian(8, 10, CV_16S, Scalar(before));
  laplacian.colRange(zero, zero + zeros).setTo(0);
  laplacian.colRange(zero + zeros, laplacian.cols).setTo(after);
  return laplacian;
}

/// @brief The same columns in `float`, with `values` in turn from the column of the first zero on.
Mat float_column_step(short before, short after, const std::vector<float>& values) {
  Mat laplacian;
  column_step(before, after, static_cast<int>(values.size())).convertTo(laplacian, CV_32F);
  for (int y = 0; y < laplacian.rows; ++y) {
    for (size_t i = 0; i < values.size(); ++i) laplacian.at<float>(y, 4 + static_cast<int>(i)) = values[i];
  }
  return laplacian;
}

/// @brief The seeds of the transposed image, as indices into the image itself, in ascending order.
IndexVector transposed_seeds(const IndexVector& seeds, Size transposed_size) {
  const auto cols = static_cast<size_t>(transposed_size.width);
  const auto rows = static_cast<size_t>(transposed_size.height);
  IndexVector result;
  for (const size_t seed : seeds) result.push_back((seed % cols) * rows + seed / cols);
  std::sort(result.begin(), result.end());
  return result;
}

/// @brief Gradients, their direction and a Laplacian.
struct ZeroCrossingInput {
  Mat gx{};
  Mat gy{};
  Mat dir{};
  Mat laplacian{};
};

// A checkerboard Laplacian under a gradient that points to the right: every pixel has a crossing next to it, those
// of the outermost rows and columns included, so a detector that reaches them reports other edges.
ZeroCrossingInput checkerboard(int rows, int cols) {
  ZeroCrossingInput in{Mat(rows, cols, CV_32F, Scalar(1)), Mat::zeros(rows, cols, CV_32F),
                       Mat::zeros(rows, cols, CV_32F), Mat(rows, cols, CV_32F)};
  for (int y = 0; y < rows; ++y) {
    for (int x = 0; x < cols; ++x) in.laplacian.at<float>(y, x) = (x + y) % 2 == 0 ? -10.F : 10.F;
  }
  return in;
}

/// @brief Run every process overload of a zero crossing detector.
template <class Zc, class LT = float>
std::vector<Crossings> detect_all(const ZeroCrossingInput& in, int border, LT low = LT{2}, LT high = LT{3}) {
  const Mat low_map(in.laplacian.size(), cv::DataType<LT>::type, Scalar(low));
  const Mat high_map(in.laplacian.size(), cv::DataType<LT>::type, Scalar(high));
  const auto turn = static_cast<float>(2 * CV_PI);

  std::vector<Crossings> results;
  const auto run = [&results](const std::string& call, const auto& detect) {
    // stale content, which the call has to replace
    Crossings result{call, Mat(2, 2, CV_8S, Scalar(5)), IndexVector{1, 2}};
    detect(result.seeds, result.dmap);
    results.push_back(result);
  };
  run("gradient, scalar thresholds",
      [&](IndexVector& seeds, Mat& dmap) { Zc::process(in.gx, in.gy, in.laplacian, low, high, seeds, dmap, border); });
  run("gradient, threshold maps", [&](IndexVector& seeds, Mat& dmap) {
    Zc::process(in.gx, in.gy, in.laplacian, low_map, high_map, seeds, dmap, border);
  });
  run("normalized gradient, scalar thresholds",
      [&](IndexVector& seeds, Mat& dmap) { Zc::processN(in.gx, in.gy, in.laplacian, low, high, seeds, dmap, border); });
  run("normalized gradient, threshold maps", [&](IndexVector& seeds, Mat& dmap) {
    Zc::processN(in.gx, in.gy, in.laplacian, low_map, high_map, seeds, dmap, border);
  });
  run("direction, scalar thresholds", [&](IndexVector& seeds, Mat& dmap) {
    Zc::process(in.dir, in.laplacian, low, high, 0.F, turn, seeds, dmap, border);
  });
  run("direction, threshold maps", [&](IndexVector& seeds, Mat& dmap) {
    Zc::process(in.dir, in.laplacian, low_map, high_map, 0.F, turn, seeds, dmap, border);
  });
  run("Laplacian only, scalar thresholds",
      [&](IndexVector& seeds, Mat& dmap) { Zc::process(in.laplacian, low, high, seeds, dmap, border); });
  run("Laplacian only, threshold maps",
      [&](IndexVector& seeds, Mat& dmap) { Zc::process(in.laplacian, low_map, high_map, seeds, dmap, border); });
  return results;
}

template <class Zc>
void expect_borders_below_the_neighbors_act_as_the_smallest() {
  const ZeroCrossingInput in = checkerboard(6, 7);
  const std::vector<Crossings> expected = detect_all<Zc>(in, 1);
  for (const int border : {0, -3, std::numeric_limits<int>::min()}) {
    const std::vector<Crossings> actual = detect_all<Zc>(in, border);
    ASSERT_EQ(actual.size(), expected.size());
    for (size_t i = 0; i < expected.size(); ++i) {
      SCOPED_TRACE(expected[i].call + ", border " + std::to_string(border));
      EXPECT_FALSE(expected[i].seeds.empty());
      EXPECT_EQ(actual[i].seeds, expected[i].seeds);
      ASSERT_EQ(actual[i].dmap.size(), expected[i].dmap.size());
      EXPECT_EQ(countNonZero(actual[i].dmap != expected[i].dmap), 0);
    }
  }
}

void expect_nothing_found(const std::vector<Crossings>& results, Size size, int border) {
  for (const Crossings& result : results) {
    SCOPED_TRACE(result.call + ", " + std::to_string(size.height) + "x" + std::to_string(size.width) + ", border " +
                 std::to_string(border));
    EXPECT_TRUE(result.seeds.empty());
    ASSERT_EQ(result.dmap.size(), size);
    ASSERT_EQ(result.dmap.type(), CV_8SC1);
    EXPECT_EQ(countNonZero(result.dmap != -1), 0);
  }
}

template <class Zc>
void expect_covering_borders_find_nothing() {
  for (const Size size : {Size(7, 5), Size(8, 6), Size(5, 7), Size(6, 8)}) {
    const ZeroCrossingInput in = checkerboard(size.height, size.width);
    const int shorter = std::min(size.width, size.height);
    const int longer = std::max(size.width, size.height);
    // half of the shorter side (rounded up), more than half, the whole side, and beyond the image
    for (const int border :
         {(shorter + 1) / 2, shorter - 1, shorter, longer, longer + 3, std::numeric_limits<int>::max()}) {
      expect_nothing_found(detect_all<Zc>(in, border), size, border);
    }
  }
  // images too small for the smallest border
  for (const Size size : {Size(1, 1), Size(2, 2), Size(2, 6), Size(6, 2)}) {
    const ZeroCrossingInput in = checkerboard(size.height, size.width);
    for (const int border : {0, 1, 2}) expect_nothing_found(detect_all<Zc>(in, border), size, border);
  }
}

/// @brief Expect every overload to find the crossing of a step between the columns 3 and 4, and no other edge.
///
/// The gradient points to the right, so the calls that take one or a direction mark column 3. The others mark
/// `column` with `direction`.
template <class LT>
void expect_step_along_rows(const Mat& laplacian, LT low, LT high, int column, int direction) {
  const ZeroCrossingInput in{Mat(laplacian.size(), CV_32F, Scalar(1)), Mat::zeros(laplacian.size(), CV_32F),
                             Mat::zeros(laplacian.size(), CV_32F), laplacian};
  for (const Crossings& result : detect_all<FastZC<float, LT, float>, LT>(in, 2, low, high)) {
    SCOPED_TRACE(result.call);
    const bool laplacian_only = result.call.rfind("Laplacian only", 0) == 0;
    const int marked = laplacian_only ? column : 3;
    IndexVector expected;
    for (int y = 2; y < laplacian.rows - 2; ++y) {
      expected.push_back(static_cast<size_t>(y * laplacian.cols + marked));
      EXPECT_EQ(result.dmap.template at<schar>(y, marked), laplacian_only ? direction : 2);
    }
    EXPECT_EQ(result.seeds, expected);
    EXPECT_EQ(countNonZero(result.dmap >= 0), static_cast<int>(expected.size()));
  }
}

/// @brief Expect `zc_base` to mark a step across the diagonal x + y = 8.5 with `direction`.
template <template <class, class> class EM>
void expect_diagonal_step(short first, short second, int direction) {
  Mat laplacian(10, 10, CV_16S, Scalar(second));
  for (int y = 0; y < laplacian.rows; ++y) {
    for (int x = 0; x < laplacian.cols && x + y < 9; ++x) laplacian.at<short>(y, x) = first;
  }
  // of the two pixels of a crossing, the one with the value closer to zero is marked
  const int sum = std::abs(first) > std::abs(second) ? 9 : 8;
  const int shift = sum - 8;
  IndexVector expected;
  for (int y = 2; y <= 6; ++y) expected.push_back(static_cast<size_t>(y * laplacian.cols + 8 - y + shift));

  const short low = 10;
  const short high = std::numeric_limits<short>::max();
  const Mat low_map(laplacian.size(), CV_16S, Scalar(low));
  const Mat high_map(laplacian.size(), CV_16S, Scalar(high));
  for (const bool threshold_maps : {false, true}) {
    SCOPED_TRACE(std::to_string(first) + " to " + std::to_string(second) +
                 (threshold_maps ? ", threshold maps" : ", scalar thresholds"));
    IndexVector seeds;
    Mat dmap;
    if (threshold_maps) {
      zc_base<short, float, NCC_BASIC, EM>(laplacian, low_map, high_map, seeds, dmap);
    } else {
      zc_base<short, float, NCC_BASIC, EM>(laplacian, low, high, seeds, dmap);
    }
    EXPECT_EQ(seeds, expected);
    EXPECT_EQ(countNonZero(dmap >= 0), static_cast<int>(expected.size()));
    for (const size_t seed : expected) EXPECT_EQ(dmap.at<schar>(static_cast<int>(seed)), direction);
  }
}

}  // namespace

class ZCTest : public ::testing::Test {
 protected:
  ZCTest() : test_img(), horizontal_img(), laplace() {}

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
    horizontal_img = Mat::zeros(8, 8, CV_8UC1);
    for (int x = 0; x < horizontal_img.cols; ++x) {
      horizontal_img.at<uchar>(2, x) = 50;
      horizontal_img.at<uchar>(3, x) = 200;
      horizontal_img.at<uchar>(4, x) = 50;
    }

    // Initialize Laplace calculator with correct template arguments
    laplace = std::make_unique<LaplaceSimple<uchar, float>>();
  }

  Mat test_img;
  Mat horizontal_img;
  std::unique_ptr<LaplaceSimple<uchar, float>> laplace;
};

TEST_F(ZCTest, VerticalEdgeZeroCrossing) {
  // Calculate Laplace
  laplace->process(test_img);

  // Create ZC with correct template arguments
  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc;
  zc.threshold(10.0f, 20.0f);

  // Process ZC
  zc.process(*laplace);

  const cv::Mat& zc_map = zc.directionMap();

  EXPECT_EQ(zc_map.size(), test_img.size());

  // Check for zero crossings near the edge
  // Note: dmap uses CV_8S (signed char), not int
  for (int y = 1; y < zc_map.rows - 1; ++y) {
    for (int x = 1; x < zc_map.cols - 1; ++x) {
      if (zc_map.at<signed char>(y, x) >= 0) {  // Non-negative values indicate zero crossings
        // Zero crossings should be near the vertical edge (column 3)
        EXPECT_TRUE(abs(x - 3) <= 3);  // Allow some tolerance
      }
    }
  }
}

TEST_F(ZCTest, HorizontalEdgeZeroCrossing) {
  // Calculate Laplace
  laplace->process(horizontal_img);

  // Create ZC
  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc;
  zc.threshold(10.0f, 20.0f);

  // Process ZC
  zc.process(*laplace);

  const cv::Mat& zc_map = zc.directionMap();

  // Check for zero crossings near the edge
  // Note: dmap uses CV_8S (signed char), not int
  for (int y = 1; y < zc_map.rows - 1; ++y) {
    for (int x = 1; x < zc_map.cols - 1; ++x) {
      if (zc_map.at<signed char>(y, x) >= 0) {  // Non-negative values indicate zero crossings
        // Zero crossings should be near the horizontal edge (row 3)
        EXPECT_TRUE(abs(y - 3) <= 3);  // Allow some tolerance
      }
    }
  }
}

TEST_F(ZCTest, ThresholdEffect) {
  // Calculate Laplace
  laplace->process(test_img);

  // High threshold ZC
  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc_high;
  zc_high.threshold(100.0f, 150.0f);
  zc_high.process(*laplace);

  const IndexVector& high_seeds = zc_high.seeds();

  // Low threshold ZC
  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc_low;
  zc_low.threshold(5.0f, 10.0f);
  zc_low.process(*laplace);

  const IndexVector& low_seeds = zc_low.seeds();

  // Lower threshold should generally find more or equal seeds
  EXPECT_GE(low_seeds.size(), high_seeds.size());
}

TEST_F(ZCTest, ZCIndex) {
  laplace->process(test_img);

  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc;
  zc.threshold(15.0f, 30.0f);
  zc.process(*laplace);

  const IndexVector& seeds = zc.seeds();

  // Validate seed indices are within image bounds
  for (const auto& seed : seeds) {
    EXPECT_LT(seed, test_img.rows * test_img.cols);
  }
}

TEST_F(ZCTest, UniformImage) {
  Mat uniform_img = Mat::ones(8, 8, CV_8UC1) * 128;

  laplace->process(uniform_img);

  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc;
  zc.threshold(5.0f, 10.0f);
  zc.process(*laplace);

  const IndexVector& seeds = zc.seeds();

  // Uniform image should have no zero crossings
  EXPECT_TRUE(seeds.empty());
}

TEST_F(ZCTest, EmptyImage) {
  Mat empty_img = Mat::zeros(5, 5, CV_8UC1);

  LaplaceSimple<uchar, float> empty_laplace;
  EXPECT_NO_THROW(empty_laplace.process(empty_img));

  ZeroCrossing<uchar, float, float, FastZC<uchar, float, float>> zc;
  EXPECT_NO_THROW(zc.process(empty_laplace));
}

TEST_F(ZCTest, PreciseClearsPixelsWithoutGradient) {
  const Mat no_gradient = Mat::zeros(8, 9, CV_32F);
  const Mat laplacian = Mat::zeros(8, 9, CV_32F);

  // The map a caller passes, or a new one, may hold any value, direction 0 included.
  Mat dmap(8, 9, CV_8S, Scalar(0));
  IndexVector seeds;
  Precise::process(no_gradient, no_gradient, laplacian, 1.F, 2.F, seeds, dmap);
  EXPECT_EQ(countNonZero(dmap != -1), 0);

  dmap.setTo(0);
  Precise::process(no_gradient, no_gradient, laplacian, laplacian, laplacian, seeds, dmap);
  EXPECT_EQ(countNonZero(dmap != -1), 0);
}

TEST_F(ZCTest, SingleZeroCountsInBothDirections) {
  struct Step {
    short before;
    short after;
    int direction_x;  // of a crossing along a row
    int direction_y;  // of a crossing along a column
  };
  for (const Step step : {Step{-100, 100, 6, 0}, Step{100, -100, 2, 4}}) {
    const Mat columns = column_step(step.before, step.after, 1);
    const Mat rows = columns.t();
    for (const bool threshold_maps : {false, true}) {
      SCOPED_TRACE(std::to_string(step.before) + " to " + std::to_string(step.after) +
                   (threshold_maps ? ", threshold maps" : ", scalar thresholds"));
      const Crossings across_columns = crossings_of("columns", columns, threshold_maps);
      const Crossings across_rows = crossings_of("rows", rows, threshold_maps);

      // one seed on the zero column in each row inside the border of 2
      IndexVector expected;
      for (int y = 2; y < columns.rows - 2; ++y) {
        expected.push_back(static_cast<size_t>(y * columns.cols + 4));
        EXPECT_EQ(across_columns.dmap.at<schar>(y, 4), step.direction_x);
        EXPECT_EQ(across_rows.dmap.at<schar>(4, y), step.direction_y);
      }
      EXPECT_EQ(across_columns.seeds, expected);
      EXPECT_EQ(transposed_seeds(across_rows.seeds, rows.size()), expected);
      EXPECT_EQ(countNonZero((across_columns.dmap >= 0) != Mat(across_rows.dmap.t() >= 0)), 0);
    }
  }
}

TEST_F(ZCTest, TwoZerosAreNoCrossing) {
  for (const short before : {static_cast<short>(-100), static_cast<short>(100)}) {
    const Mat columns = column_step(before, static_cast<short>(-before), 2);
    for (const Mat& laplacian : {columns, Mat(columns.t())}) {
      for (const bool threshold_maps : {false, true}) {
        const Crossings result = crossings_of("two zeros", laplacian, threshold_maps);
        SCOPED_TRACE(std::to_string(before) + ", " + std::to_string(laplacian.rows) + " rows" +
                     (threshold_maps ? ", threshold maps" : ", scalar thresholds"));
        EXPECT_TRUE(result.seeds.empty());
        EXPECT_EQ(countNonZero(result.dmap != -1), 0);
      }
    }
  }
}

TEST_F(ZCTest, TouchingZeroIsNoCrossing) {
  // for float, what counts as zero: both signed zeros and small values of either sign
  const std::vector<std::vector<float>> float_zeros{
      {0.F}, {-0.F}, {0.0005F}, {-0.0005F}, {0.0005F, -0.0005F}, {-0.0005F, 0.0005F}};
  for (const short side : {static_cast<short>(-100), static_cast<short>(100)}) {
    const Mat short_columns = column_step(side, side, 1);
    for (const bool threshold_maps : {false, true}) {
      SCOPED_TRACE(std::to_string(side) + (threshold_maps ? ", threshold maps" : ", scalar thresholds"));
      for (const Mat& laplacian : {short_columns, Mat(short_columns.t())}) {
        SCOPED_TRACE("short, " + std::to_string(laplacian.rows) + " rows");
        const Crossings result = crossings_of("short", laplacian, threshold_maps);
        EXPECT_TRUE(result.seeds.empty());
        EXPECT_EQ(countNonZero(result.dmap != -1), 0);
      }
      for (const std::vector<float>& zeros : float_zeros) {
        const Mat float_columns = float_column_step(side, side, zeros);
        for (const Mat& laplacian : {float_columns, Mat(float_columns.t())}) {
          SCOPED_TRACE("float, zero " + std::to_string(zeros.front()) + " (sign " +
                       (std::signbit(zeros.front()) ? "-" : "+") + "), " + std::to_string(zeros.size()) + " wide, " +
                       std::to_string(laplacian.rows) + " rows");
          // thresholds of 0, which any step exceeds
          const Crossings result = crossings_of<float>("float", laplacian, threshold_maps, 0.F, 0.F);
          EXPECT_TRUE(result.seeds.empty());
          EXPECT_EQ(countNonZero(result.dmap != -1), 0);
        }
      }
    }
  }
}

TEST_F(ZCTest, SignChangeThroughASmallFloatCountsOnce) {
  for (const short before : {static_cast<short>(-100), static_cast<short>(100)}) {
    for (const float zero : {0.F, -0.F, 0.0005F, -0.0005F}) {
      const Mat columns = float_column_step(before, static_cast<short>(-before), {zero});
      for (const bool threshold_maps : {false, true}) {
        SCOPED_TRACE(std::to_string(before) + ", zero " + std::to_string(zero) + " (sign " +
                     (std::signbit(zero) ? "-" : "+") + ")" +
                     (threshold_maps ? ", threshold maps" : ", scalar thresholds"));
        const Crossings across_columns = crossings_of<float>("columns", columns, threshold_maps, 0.F, 0.F);
        const Crossings across_rows = crossings_of<float>("rows", columns.t(), threshold_maps, 0.F, 0.F);

        // the pixel of the small value in each row inside the border of 2, and no other edge
        IndexVector expected;
        for (int y = 2; y < columns.rows - 2; ++y) {
          expected.push_back(static_cast<size_t>(y * columns.cols + 4));
          EXPECT_EQ(across_columns.dmap.at<schar>(y, 4), before < 0 ? 6 : 2);
          EXPECT_EQ(across_rows.dmap.at<schar>(4, y), before < 0 ? 0 : 4);
        }
        EXPECT_EQ(across_columns.seeds, expected);
        EXPECT_EQ(transposed_seeds(across_rows.seeds, Size(columns.rows, columns.cols)), expected);
        EXPECT_EQ(countNonZero(across_columns.dmap >= 0), static_cast<int>(expected.size()));
        EXPECT_EQ(countNonZero(across_rows.dmap >= 0), static_cast<int>(expected.size()));
      }
    }
  }
}

TEST_F(ZCTest, StepsBeyondShortCount) {
  struct Step {
    short before;
    short after;
    int column;       // marked without a gradient: the value closer to zero, the left one of equal ones
    int direction_x;  // of a crossing along a row, without a gradient
    int direction_y;  // of a crossing along a column, without a gradient
    int diagonal8;
  };
  // the steps of 60000 and 65535 exceed `short`, and so does the upper threshold plus one
  const short low = 10;
  const short high = std::numeric_limits<short>::max();
  for (const Step step : {Step{-30000, 30000, 3, 6, 0, 7}, Step{30000, -30000, 3, 2, 4, 3},
                          Step{-32768, 32767, 4, 6, 0, 7}, Step{32767, -32768, 3, 2, 4, 3}}) {
    SCOPED_TRACE(std::to_string(step.before) + " to " + std::to_string(step.after));
    const Mat columns = column_step(step.before, step.after, 0);
    expect_step_along_rows<short>(columns, low, high, step.column, step.direction_x);

    for (const bool threshold_maps : {false, true}) {
      const Crossings across_rows = crossings_of("rows", columns.t(), threshold_maps, low, high);
      SCOPED_TRACE(threshold_maps ? "across rows, threshold maps" : "across rows, scalar thresholds");
      IndexVector expected;
      for (int x = 2; x < columns.rows - 2; ++x) {
        EXPECT_EQ(across_rows.dmap.at<schar>(step.column, x), step.direction_y);
        expected.push_back(static_cast<size_t>(step.column * columns.rows + x));
      }
      EXPECT_EQ(across_rows.seeds, expected);
      EXPECT_EQ(countNonZero(across_rows.dmap >= 0), static_cast<int>(expected.size()));
    }

    expect_diagonal_step<EZCMap8>(step.before, step.after, step.diagonal8);
    expect_diagonal_step<EZCMap4>(step.before, step.after, 3);
  }

  // a step of an `int` Laplacian that exceeds `int`
  Mat int_columns;
  column_step(-20000, 20000, 0).convertTo(int_columns, CV_32S, 100000);
  SCOPED_TRACE("int");
  expect_step_along_rows<int>(int_columns, 10, 2000000000, 3, 6);
}

TEST_F(ZCTest, BorderBelowTheNeighborsActsAsTheSmallest) {
  {
    SCOPED_TRACE("FastZC");
    expect_borders_below_the_neighbors_act_as_the_smallest<Fast>();
  }
  {
    SCOPED_TRACE("PreciseZC");
    expect_borders_below_the_neighbors_act_as_the_smallest<Precise>();
  }
  {
    SCOPED_TRACE("PreciseZC, cubic");
    expect_borders_below_the_neighbors_act_as_the_smallest<PreciseCubic>();
  }
}

TEST_F(ZCTest, WithoutGradientTheSmallestBorderIsWiderBelowAndRight) {
  // Of each pair of pixels in a row the left one is an edge, so an odd number of searched columns ends in one.
  const Mat laplacian = checkerboard(6, 8).laplacian;
  const Mat low(laplacian.size(), CV_32F, Scalar(2));
  const Mat high(laplacian.size(), CV_32F, Scalar(3));
  // The search looks one pixel to the left and above, and two to the right and below.
  const cv::Range searched_rows(1, laplacian.rows - 2);
  const cv::Range searched_cols(1, laplacian.cols - 2);
  for (const bool threshold_maps : {false, true}) {
    SCOPED_TRACE(threshold_maps ? "threshold maps" : "scalar thresholds");
    IndexVector seeds;
    Mat dmap;
    if (threshold_maps) {
      Fast::process(laplacian, low, high, seeds, dmap, 1);
    } else {
      Fast::process(laplacian, 2.F, 3.F, seeds, dmap, 1);
    }
    const Mat edges = dmap >= 0;
    EXPECT_GT(countNonZero(edges.row(searched_rows.start)), 0);
    EXPECT_GT(countNonZero(edges.row(searched_rows.end - 1)), 0);
    EXPECT_GT(countNonZero(edges.col(searched_cols.start)), 0);
    EXPECT_GT(countNonZero(edges.col(searched_cols.end - 1)), 0);
    EXPECT_EQ(countNonZero(edges), countNonZero(edges(searched_rows, searched_cols)));
  }
}

TEST_F(ZCTest, BorderCoveringTheImageFindsNothing) {
  {
    SCOPED_TRACE("FastZC");
    expect_covering_borders_find_nothing<Fast>();
  }
  {
    SCOPED_TRACE("PreciseZC");
    expect_covering_borders_find_nothing<Precise>();
  }
  {
    SCOPED_TRACE("PreciseZC, cubic");
    expect_covering_borders_find_nothing<PreciseCubic>();
  }
}

TEST_F(ZCTest, NormalizedGradientFindsTheSameCrossings) {
  // values of random sign and size, so every neighbor has crossings to find
  Mat laplacian(12, 13, CV_32F);
  RNG rng(42);
  for (int y = 0; y < laplacian.rows; ++y) {
    for (int x = 0; x < laplacian.cols; ++x) {
      const float value = rng.uniform(1.F, 10.F);
      laplacian.at<float>(y, x) = rng.uniform(0, 2) == 0 ? -value : value;
    }
  }
  const Mat low_map(laplacian.size(), CV_32F, Scalar(1));
  const Mat high_map(laplacian.size(), CV_32F, Scalar(2));

  // two angles in every octant, none where a gradient component rounds either way
  for (const int degrees : {0, 20, 45, 70, 90, 110, 135, 160, 180, 200, 225, 250, 270, 290, 315, 340}) {
    SCOPED_TRACE(std::to_string(degrees) + " degrees");
    const double angle = degrees * CV_PI / 180;
    const Mat gx(laplacian.size(), CV_32F, Scalar(std::cos(angle)));
    const Mat gy(laplacian.size(), CV_32F, Scalar(std::sin(angle)));

    Mat expected_dmap, dmap;
    IndexVector expected_seeds, seeds;
    Fast::process(gx, gy, laplacian, 1.F, 2.F, expected_seeds, expected_dmap);
    Fast::processN(gx, gy, laplacian, 1.F, 2.F, seeds, dmap);
    EXPECT_FALSE(expected_seeds.empty());
    EXPECT_EQ(seeds, expected_seeds);
    EXPECT_EQ(countNonZero(dmap != expected_dmap), 0);

    Fast::process(gx, gy, laplacian, low_map, high_map, expected_seeds, expected_dmap);
    Fast::processN(gx, gy, laplacian, low_map, high_map, seeds, dmap);
    EXPECT_FALSE(expected_seeds.empty());
    EXPECT_EQ(seeds, expected_seeds);
    EXPECT_EQ(countNonZero(dmap != expected_dmap), 0);
  }
}
