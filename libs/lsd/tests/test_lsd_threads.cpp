//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_lsd_threads.cpp
/// @brief Tests of detectors used from several threads at once, each thread with its own detector.
/// Run with --config=tsan to have ThreadSanitizer watch the accesses.

#include <lsd/lsd_burns.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_fbw.hpp>
#include <lsd/lsd_hcv.hpp>
#include <lsd/lsd_ld.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstddef>
#include <latch>
#include <thread>
#include <vector>

namespace {

constexpr std::size_t kThreads = 4;
constexpr int kRounds = 3;

/// Runs work(index) on kThreads threads that start together and joins them.
template <class Work>
void run_together(Work work) {
  std::latch start(static_cast<std::ptrdiff_t>(kThreads));
  std::vector<std::jthread> threads;
  threads.reserve(kThreads);
  for (std::size_t i = 0; i != kThreads; ++i) {
    threads.emplace_back([&start, &work, i] {
      start.arrive_and_wait();
      work(i);
    });
  }
}

/// Lets every thread ask its own detector for the descriptors. The table behind them is built by
/// the first call in the process, so nothing may have asked for it before.
template <class Detector>
void expect_one_table(std::size_t layers) {
  std::array<Detector, kThreads> detectors{};
  std::array<const lsfm::DataDescriptor*, kThreads> tables{};
  std::array<std::size_t, kThreads> sizes{};
  run_together([&](std::size_t i) {
    tables[i] = &detectors[i].imageDataDescriptor();
    sizes[i] = tables[i]->size();
  });
  for (std::size_t i = 0; i != kThreads; ++i) {
    EXPECT_EQ(tables[i], tables[0]);
    EXPECT_EQ(sizes[i], layers);
  }
}

/// A turned rectangle, a disk and a few strokes; each variant places them differently.
cv::Mat shapes(int variant) {
  const int shift = 7 * variant;
  cv::Mat image(200, 260, CV_8U, cv::Scalar(60));
  const std::vector<cv::Point> corners{{30 + shift, 40}, {110 + shift, 20}, {130, 100 + shift}, {50, 120 + shift}};
  cv::fillConvexPoly(image, corners, cv::Scalar(180));
  cv::circle(image, {190, 130 - shift}, 45, cv::Scalar(180), cv::FILLED);
  cv::line(image, {10, 180 - shift}, {250, 160 + shift}, cv::Scalar(220), 3);
  cv::line(image, {230 - shift, 10}, {170, 70 + shift}, cv::Scalar(10), 2);
  cv::GaussianBlur(image, image, {0, 0}, 0.8);
  return image;
}

/// The end points of lines, as x1, y1, x2, y2.
using Lines = std::vector<std::array<double, 4>>;

/// The end points of every line a detector finds.
template <class Detector>
Lines find_lines(Detector& detector, const cv::Mat& image) {
  detector.detect(image);
  Lines lines;
  for (const auto& segment : detector.lineSegments()) {
    const auto ends = segment.endPoints();
    lines.push_back({ends[0], ends[1], ends[2], ends[3]});
  }
  return lines;
}

/// Compares what each thread finds with its own detector on its own image with what one thread
/// found before.
template <class Detector>
void expect_serial_results() {
  std::array<cv::Mat, kThreads> images;
  std::array<Lines, kThreads> serial;
  for (std::size_t i = 0; i != kThreads; ++i) {
    images[i] = shapes(static_cast<int>(i));
    Detector detector{};
    serial[i] = find_lines(detector, images[i]);
    ASSERT_FALSE(serial[i].empty());
  }

  std::array<Detector, kThreads> detectors{};
  std::array<std::array<Lines, kRounds>, kThreads> parallel;
  run_together([&](std::size_t i) {
    for (auto& lines : parallel[i]) lines = find_lines(detectors[i], images[i]);
  });
  for (std::size_t i = 0; i != kThreads; ++i) {
    for (const auto& lines : parallel[i]) EXPECT_EQ(lines, serial[i]) << "thread " << i;
  }
}

}  // namespace

// The first test of this file: the tables must not have been built yet.
TEST(LsdThreads, DescriptorsAreBuiltOnce) {
  expect_one_table<lsfm::LsdCC<double>>(5);
  expect_one_table<lsfm::LsdBurns<double>>(5);
  expect_one_table<lsfm::LsdFBW<double>>(4);
  expect_one_table<lsfm::LsdEL<double>>(5);
  expect_one_table<lsfm::LsdEP<double>>(5);
  expect_one_table<lsfm::LsdHoughP<double>>(6);
  expect_one_table<lsfm::LdHough<double>>(6);
  expect_one_table<lsfm::LsdLdES<lsfm::LdHough<double>>>(6);
}

TEST(LsdThreads, EachDetectorMatchesItsSerialResult) {
  expect_serial_results<lsfm::LsdCC<double>>();
  expect_serial_results<lsfm::LsdCP<double>>();
  expect_serial_results<lsfm::LsdBurns<double>>();
  expect_serial_results<lsfm::LsdFBW<double>>();
  expect_serial_results<lsfm::LsdEL<double>>();
  expect_serial_results<lsfm::LsdEP<double>>();
  expect_serial_results<lsfm::LsdHoughP<double>>();
  expect_serial_results<lsfm::LsdHough<double>>();
  expect_serial_results<lsfm::LsdLdES<lsfm::LdHough<double>>>();
}
