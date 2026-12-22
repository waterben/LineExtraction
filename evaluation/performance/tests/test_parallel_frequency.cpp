/// @file test_parallel_frequency.cpp
/// @brief Holds the multi-threaded CPU baseline of the frequency-domain
/// operators to the single-threaded CPU classes it stands beside

#include "evaluation/performance/support/parallel_frequency.hpp"
#include <gpu/detail/frequency_bank.hpp>
#include <gpu/frequency.hpp>
#include <imgproc/pc_lgf.hpp>
#include <imgproc/pc_sqf.hpp>
#include <imgproc/quadratureLGF.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <string>

namespace {

using lsfm::PhaseCongruencyKind;
using lsfm::PhaseCongruencySpec;
using lsfm::perf::ParallelFrequencyFilter;

/// @brief Shapes on a slightly noisy ground, so that phase congruency has features
cv::Mat scene(cv::Size size, unsigned seed) {
  cv::Mat img(size, CV_8UC1);
  cv::RNG rng(seed);
  rng.fill(img, cv::RNG::UNIFORM, 58, 63);
  cv::rectangle(img, cv::Rect(size.width / 8, size.height / 8, size.width / 3, size.height / 2), cv::Scalar(190),
                cv::FILLED);
  cv::circle(img, cv::Point(2 * size.width / 3, size.height / 2), size.height / 5, cv::Scalar(230), cv::FILLED);
  return img;
}

/// @brief Expect the images to agree within a part of the reference's largest value
void expectClose(const cv::Mat& actual, const cv::Mat& expected, double relative, const std::string& what) {
  ASSERT_EQ(actual.size(), expected.size()) << what;
  ASSERT_EQ(actual.type(), expected.type()) << what;
  EXPECT_TRUE(cv::checkRange(actual)) << what << " is not finite";
  const double largest = cv::norm(expected, cv::NORM_INF);
  EXPECT_GT(largest, 0.0) << what;
  EXPECT_LE(cv::norm(actual, expected, cv::NORM_INF), relative * largest) << what;
}

/// @brief Compare the baseline with a CPU class on two images of one size, so the second run reuses the buffers
template <class Cpu, class Magnitude>
void expectMatches(ParallelFrequencyFilter& parallel, Cpu& cpu, cv::Size size, const Magnitude& magnitude) {
  for (const unsigned seed : {3U, 4U}) {
    const cv::Mat img = scene(size, seed);
    parallel.process(img);
    cpu.process(img);
    cv::Mat ox, oy, expected_ox, expected_oy;
    parallel.odd(ox, oy);
    cpu.odd(expected_ox, expected_oy);
    expectClose(parallel.even(), cpu.even(), 1e-3, "even");
    expectClose(ox, expected_ox, 1e-3, "odd x");
    expectClose(oy, expected_oy, 1e-3, "odd y");
    expectClose(parallel.magnitude(), magnitude(cpu), 5e-3, "magnitude");
  }
}

// 640 x 480 is its own DFT size, 811 x 601 is padded to 864 x 625 and 361 x 241 to 375 x 243, two odd sides.
const cv::Size kSizes[] = {cv::Size(640, 480), cv::Size(811, 601), cv::Size(361, 241)};

TEST(ParallelFrequency, QuadratureMatchesTheCpuClass) {
  for (const cv::Size& size : kSizes) {
    SCOPED_TRACE(size);
    ParallelFrequencyFilter parallel(lsfm::detail::make_quadrature_lgf_bank(size, lsfm::QuadratureLgfSpec()));
    lsfm::QuadratureLGF<uchar, float> cpu;
    expectMatches(parallel, cpu, size, [](const auto& op) { return op.odd(); });
  }
}

TEST(ParallelFrequency, PhaseCongruencyMatchesTheCpuClasses) {
  for (const cv::Size& size : kSizes) {
    SCOPED_TRACE(size);
    PhaseCongruencySpec spec;
    ParallelFrequencyFilter lgf(lsfm::detail::make_phase_congruency_bank(size, spec));
    lsfm::PCLgf<uchar, float> cpu_lgf;
    expectMatches(lgf, cpu_lgf, size, [](const auto& op) { return op.phaseCongruency(); });

    spec.kind = PhaseCongruencyKind::kSqf;
    ParallelFrequencyFilter sqf(lsfm::detail::make_phase_congruency_bank(size, spec));
    lsfm::PCSqf<uchar, float> cpu_sqf;
    expectMatches(sqf, cpu_sqf, size, [](const auto& op) { return op.phaseCongruency(); });
  }
}

TEST(ParallelFrequency, TheThreadCountDoesNotChangeTheResult) {
  const cv::Size size(640, 480);
  const cv::Mat img = scene(size, 5);
  ParallelFrequencyFilter parallel(lsfm::detail::make_phase_congruency_bank(size, PhaseCongruencySpec()));
  cv::Mat single;
  {
    const lsfm::perf::SingleThreadScope scope;
    parallel.process(img);
    single = parallel.magnitude().clone();
  }
  cv::setNumThreads(3);
  parallel.process(img);
  cv::setNumThreads(-1);
  EXPECT_EQ(cv::norm(parallel.magnitude(), single, cv::NORM_INF), 0.0);
}

TEST(ParallelFrequency, AnImageOfAnotherSizeIsRefused) {
  ParallelFrequencyFilter parallel(lsfm::detail::make_quadrature_lgf_bank(cv::Size(64, 48), lsfm::QuadratureLgfSpec()));
  EXPECT_THROW(parallel.process(scene(cv::Size(80, 48), 1)), cv::Exception);
}

}  // namespace
