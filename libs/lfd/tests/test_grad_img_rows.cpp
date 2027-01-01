/// @file test_grad_img_rows.cpp
/// @brief Tests of the rows beside a line and of the values made from their sums

#include <geometry/line.hpp>
#include <lfd/LRDescriptor.hpp>
#include <lfd/detail/grad_img_rows.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace {

using Rows = lsfm::detail::GradImgRows<float>;
using Line = lsfm::LineSegment<float>;

Line line(float x1, float y1, float x2, float y2) { return Line(lsfm::Vec4<float>(x1, y1, x2, y2)); }

void expect_point(const lsfm::Vec2<float>& actual, float x, float y) {
  EXPECT_FLOAT_EQ(lsfm::getX(actual), x);
  EXPECT_FLOAT_EQ(lsfm::getY(actual), y);
}

TEST(GradImgRows, RowsLieBesideTheLineAndAreCenteredOnIt) {
  // Along x from 10 to 20: ten positions from 10.5 to 19.5, the first row 3 pixels along the normal.
  const Line along_x = line(10.0F, 40.0F, 20.0F, 40.0F);
  const Rows rows(along_x, 2, 2, 3.0F, 1.0F, 1.0F);
  EXPECT_EQ(rows.steps(), 10);
  expect_point(rows.along(), 1.0F, 0.0F);
  expect_point(rows.across(), 2.0F * along_x.normalX(), 2.0F * along_x.normalY());
  expect_point(rows.first(), 10.5F, 40.0F + 3.0F * along_x.normalY());
}

TEST(GradImgRows, DirectionTurnsTheRowsAndStepSpreadsThePositions) {
  const Line along_y = line(30.0F, 10.0F, 30.0F, 22.5F);
  const Rows rows(along_y, 2, 5, -1.0F, -0.5F, 4.0F);
  // 12 whole pixels in steps of 4, and rows 5 times -0.5 apart.
  EXPECT_EQ(rows.steps(), 3);
  expect_point(rows.along(), 0.0F, 4.0F);
  expect_point(rows.across(), -2.5F * along_y.normalX(), -2.5F * along_y.normalY());
  expect_point(rows.first(), 30.0F - along_y.normalX(), 16.25F - 5.5F);
}

TEST(GradImgRows, AShortLineCountsAsOnePixelAndALongStepGivesNoPosition) {
  const Line point = line(5.0F, 5.0F, 5.5F, 5.0F);
  EXPECT_EQ(Rows(point, 2, 2, 0.0F, 1.0F, 1.0F).steps(), 1);
  expect_point(Rows(point, 2, 2, 0.0F, 1.0F, 1.0F).first(), 5.25F, 5.0F);
  EXPECT_EQ(Rows(line(0.0F, 0.0F, 9.0F, 0.0F), 2, 2, 0.0F, 1.0F, 9.5F).steps(), 0);
}

TEST(GradImgRows, ValuesAreMeansAndDeviationsOverAllRowsWithTheImageTwice) {
  // Four positions in each of two rows, so every sum is divided by eight.
  const Rows rows(line(0.0F, 0.0F, 4.0F, 0.0F), 2, 2, 0.0F, 1.0F, 1.0F);
  const float sums[Rows::kValuesPerRow] = {8.0F, 16.0F, 0.0F, 24.0F, 32.0F, 40.0F, 104.0F, 0.0F, 200.0F, 200.0F};
  float values[Rows::kValuesPerRow] = {};
  rows.values(sums, values);
  const float expected[Rows::kValuesPerRow] = {1.0F, 2.0F, 0.0F, 3.0F, 8.0F, 2.0F, 3.0F, 0.0F, 4.0F, 6.0F};
  for (int i = 0; i != Rows::kValuesPerRow; ++i) EXPECT_FLOAT_EQ(values[i], expected[i]) << "value " << i;
}

TEST(GradImgRows, ValuesWithoutAPositionAreNotNumbers) {
  const Rows rows(line(0.0F, 0.0F, 4.0F, 0.0F), 2, 2, 0.0F, 1.0F, 5.0F);
  const float sums[Rows::kValuesPerRow] = {};
  float values[Rows::kValuesPerRow] = {};
  rows.values(sums, values);
  for (int i = 0; i != Rows::kValuesPerRow; ++i) EXPECT_TRUE(std::isnan(values[i])) << "value " << i;
}

TEST(GradImgRows, TheLeftRightDescriptorOfAStepEdgeIsTheOneWorkedOutByHand) {
  // Bright below y = 20 and dark above it, with a gradient of 100 across the edge in the rows 19 and 20.
  cv::Mat gx(40, 40, CV_16SC1, cv::Scalar(0));
  cv::Mat gy(40, 40, CV_16SC1, cv::Scalar(0));
  cv::Mat img(40, 40, CV_8UC1, cv::Scalar(0));
  gy.rowRange(19, 21).setTo(100);
  img.rowRange(20, 40).setTo(200);
  lsfm::FdcGenericLR<float, Line, lsfm::GchGradImgInterpolate<float>> creator({{"gx", gx}, {"gy", gy}, {"img", img}},
                                                                              -1.0F);
  const Line edge = line(10.0F, 20.0F, 30.0F, 20.0F);
  cv::Mat descriptor;
  creator.create(edge, descriptor);
  ASSERT_EQ(descriptor.cols, 40);
  // The left side's rows lie one pixel against the normal and one along it, the right side's the other way around. At
  // y = 19 the image is dark, at y = 21 bright without a gradient; every mean is over both rows of a side.
  const bool first_is_above = edge.normalY() > 0;
  for (int row = 0; row != 4; ++row) {
    const bool above = (row == 0 || row == 3) == first_is_above;
    const int across = edge.normalY() > 0 ? 2 : 3;
    const float* const values = descriptor.ptr<float>() + static_cast<std::ptrdiff_t>(row) * 10;
    for (int i = 0; i != 10; ++i) {
      float expected = 0.0F;
      if (above && i == across) expected = 50.0F;           // half of 100
      if (above && i == across + 5) expected = 50.0F;       // the root of 100^2 / 2 - 50^2
      if (!above && (i == 4 || i == 9)) expected = 200.0F;  // twice the half of 200, and twice its deviation
      EXPECT_NEAR(values[i], expected, 0.01F) << "row " << row << ", value " << i;
    }
  }
}

/// @brief The left-right descriptor written out position by position, without the class the library uses.
std::vector<float> written_out(const Line& line, const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& img) {
  const auto pixel = [&](float x, float y) {
    const int col = std::clamp(static_cast<int>(std::floor(x + 0.5)), 0, img.cols - 1);
    const int row = std::clamp(static_cast<int>(std::floor(y + 0.5)), 0, img.rows - 1);
    return cv::Point(col, row);
  };
  const lsfm::Vec2<float> along = line.direction();
  const int length = std::max(1, static_cast<int>(line.length()));
  const auto norm = static_cast<float>(1.0 / (length * 2));
  std::vector<float> descriptor;
  for (const float side : {1.0F, -1.0F}) {
    lsfm::Vec2<float> row =
        line.line2world(lsfm::Vec2<float>(-((static_cast<float>(length) - 1) / 2), -side), line.centerPoint());
    for (int i = 0; i != 2; ++i) {
      std::array<float, 5> means{};
      std::array<float, 5> squares{};
      lsfm::Vec2<float> position = row;
      for (int step = 0; step != length; ++step) {
        const cv::Point at = pixel(lsfm::getX(position), lsfm::getY(position));
        const lsfm::Vec2<float> gradient(gx.at<short>(at), gy.at<short>(at));
        const float parts[] = {line.project(gradient), line.normalProject(gradient)};
        for (std::size_t k = 0; k != 2; ++k) {
          const std::size_t slot = parts[k] < 0 ? 2 * k + 1 : 2 * k;
          means[slot] += std::abs(parts[k]);
          squares[slot] += parts[k] * parts[k];
        }
        const float intensity = img.at<uchar>(at);
        means[4] += intensity;
        squares[4] += intensity * intensity;
        position += along;
      }
      for (std::size_t k = 0; k != 5; ++k) {
        const float mean = means[k] * norm;
        const float deviation = std::sqrt(squares[k] * norm - mean * mean);
        means[k] = k == 4 ? 2 * mean : mean;
        squares[k] = k == 4 ? 2 * deviation : deviation;
      }
      descriptor.insert(descriptor.end(), means.begin(), means.end());
      descriptor.insert(descriptor.end(), squares.begin(), squares.end());
      row += lsfm::Vec2<float>(-lsfm::getY(along) * (2 * side), lsfm::getX(along) * (2 * side));
    }
  }
  return descriptor;
}

TEST(GradImgRows, TheLeftRightDescriptorOfSlantedLinesIsTheOneWrittenOut) {
  cv::RNG rng(5);
  cv::Mat gx(120, 160, CV_16SC1);
  cv::Mat gy(120, 160, CV_16SC1);
  cv::Mat img(120, 160, CV_8UC1);
  rng.fill(gx, cv::RNG::UNIFORM, -1020, 1021);
  rng.fill(gy, cv::RNG::UNIFORM, -1020, 1021);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  lsfm::FdcGenericLR<float, Line, lsfm::GchGradImgInterpolate<float>> creator({{"gx", gx}, {"gy", gy}, {"img", img}},
                                                                              -1.0F);
  [[maybe_unused]] int lines_apart = 0;
  for (int i = 0; i != 500; ++i) {
    // Some of them leave the image.
    const Line slanted = line(rng.uniform(-20.0F, 180.0F), rng.uniform(-20.0F, 140.0F), rng.uniform(-20.0F, 180.0F),
                              rng.uniform(-20.0F, 140.0F));
    cv::Mat descriptor;
    creator.create(slanted, descriptor);
    const std::vector<float> expected = written_out(slanted, gx, gy, img);
    ASSERT_EQ(descriptor.cols, static_cast<int>(expected.size()));
    [[maybe_unused]] bool apart = false;
    for (std::size_t value = 0; value != expected.size(); ++value) {
      const float actual = descriptor.at<float>(0, static_cast<int>(value));
      if (std::isnan(expected[value])) {
        ASSERT_TRUE(std::isnan(actual)) << "line " << i << ", value " << value;
      } else {
#if defined(LSFM_FAST_MATH)
        // Sums are reordered, so the last digits of values up to some hundred differ.
        apart = apart || !(std::abs(actual - expected[value]) <= 1e-3F);
#else
        ASSERT_EQ(actual, expected[value]) << "line " << i << ", value " << value;
#endif
      }
    }
#if defined(LSFM_FAST_MATH)
    lines_apart += apart ? 1 : 0;
#endif
  }
#if defined(LSFM_FAST_MATH)
  // A position right between two pixels can be rounded to either, which moves the values of its row by far more than
  // the last digits. That is rare.
  EXPECT_LE(lines_apart, 5);
#endif
}

}  // namespace
