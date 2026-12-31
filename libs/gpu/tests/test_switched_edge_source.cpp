//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_switched_edge_source.cpp
/// @brief Tests of the edge source that follows the backend policy, alone and inside the line detectors

#include <gpu/calibration.hpp>
#include <gpu/edge_source.hpp>
#include <gpu/environment.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_hcv.hpp>
#include <lsd/lsd_ld.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::DerivativeGradient;
using lsfm::EdgeSourceGRAD;
using lsfm::FastNMS4;
using lsfm::FastNMS8;
using lsfm::NonMaximaSuppression;
using lsfm::NV;
using lsfm::QuadraticMagnitude;
using lsfm::SwitchedEdgeSource;
using lsfm::SwitchedSobelEdgeSource;
using lsfm::ThresholdOtsu;

template <template <class, class> class DERIVATIVE, class NMS, class FT = float>
using CpuEdges = EdgeSourceGRAD<DerivativeGradient<uchar, short, int, FT, DERIVATIVE, QuadraticMagnitude>,
                                NonMaximaSuppression<short, int, FT, NMS>>;

using Sobel8 = CpuEdges<lsfm::SobelDerivative, FastNMS8<short, int, float>>;
using Sobel4 = CpuEdges<lsfm::SobelDerivative, FastNMS4<short, int, float>>;
using Scharr8 = CpuEdges<lsfm::ScharrDerivative, FastNMS8<short, int, float>>;
using Gauss8 = CpuEdges<lsfm::GaussianDerivative, FastNMS8<short, int, float>>;
using Gauss4 = CpuEdges<lsfm::GaussianDerivative, FastNMS4<short, int, float>>;
template <class LAPLACE, class ZC, class FT = float>
using LaplaceEdges =
    lsfm::EdgeSourceLAPLACE<LAPLACE,
                            DerivativeGradient<uchar, short, int, FT, lsfm::SobelDerivative, QuadraticMagnitude>,
                            lsfm::ZeroCrossing<short, short, FT, ZC>>;

using Laplace3 = lsfm::LaplaceSimple<uchar, short>;
using LaplaceLoG = lsfm::LoG<uchar, short>;
using LaplaceOpenCv = lsfm::LaplaceCV<uchar, short>;
using Zc8 = lsfm::FastZC<short, short, float>;
using Zc4 = lsfm::FastZC<short, short, float, lsfm::NCC_BASIC, lsfm::EZCMap4>;
using Zc8First = lsfm::FastZC<short, short, float, lsfm::NCC_NONE>;
using Zc8Double = lsfm::FastZC<short, short, double>;

using Simple8 = LaplaceEdges<Laplace3, Zc8>;
using Simple4 = LaplaceEdges<Laplace3, Zc4>;
using SimpleFirst = LaplaceEdges<Laplace3, Zc8First>;
using SimpleDouble = LaplaceEdges<Laplace3, Zc8Double, double>;
// The detector's own precision counts, not that of the class around it.
using SimpleMixed = LaplaceEdges<Laplace3, Zc8, double>;
using LoG8 = LaplaceEdges<LaplaceLoG, Zc8>;
using OpenCv8 = LaplaceEdges<LaplaceOpenCv, Zc8>;
using OpenCv4 = LaplaceEdges<LaplaceOpenCv, Zc4>;

using SobelDouble = CpuEdges<lsfm::SobelDerivative, FastNMS8<short, int, double>, double>;

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

BackendContext context_of(bool usable) {
  BackendContext context;
  context.cuda_usable = usable;
  return context;
}

/// Noise under a few shapes: edges of every direction, equal neighbors and flat parts.
cv::Mat test_image(int rows = 97, int cols = 131) {
  cv::Mat img(rows, cols, CV_8UC1);
  cv::RNG rng(11);
  rng.fill(img, cv::RNG::UNIFORM, 0, 64);
  cv::circle(img, cv::Point(cols / 2, rows / 2), rows / 4, cv::Scalar(255), cv::FILLED);
  cv::rectangle(img, cv::Rect(3, 3, cols / 4, rows / 4), cv::Scalar(180), cv::FILLED);
  cv::line(img, cv::Point(0, rows - 1), cv::Point(cols - 1, rows / 2), cv::Scalar(120), 3);
  return img;
}

bool equal(const cv::Mat& a, const cv::Mat& b) {
  return a.size() == b.size() && a.type() == b.type() && cv::norm(a, b, cv::NORM_INF) == 0.0;
}

/// Expect an estimator to find the same threshold in both sources.
template <class SWITCHED, class CPU, int N, class FT>
void expect_equal_threshold(const SWITCHED& switched, const CPU& cpu, const ThresholdOtsu<int, N, FT>& estimator) {
  EXPECT_EQ(switched.threshold(estimator), estimator.process(cpu.magnitude())) << N << " bins";
}

/// Expect every result of a source to equal the CPU source's with the same options.
template <class CPU>
void expect_equals_cpu(const SwitchedEdgeSource<CPU>& switched, const cv::Mat& img) {
  CPU cpu;
  cpu.value(switched.values());
  // A Laplacian's option may hide the gradient's of the same name.
  cpu.responseFilter().value(switched.responseFilter().values());
  cpu.process(img);
  EXPECT_TRUE(equal(switched.gx(), cpu.gx()));
  EXPECT_TRUE(equal(switched.gy(), cpu.gy()));
  EXPECT_TRUE(equal(switched.magnitude(), cpu.magnitude()));
  EXPECT_TRUE(equal(switched.direction(), cpu.direction()));
  EXPECT_TRUE(equal(switched.directionMap(), cpu.directionMap()));
  EXPECT_EQ(switched.seeds(), cpu.seeds());
  EXPECT_EQ(switched.magnitudeMax(), cpu.magnitudeMax());
  EXPECT_TRUE(equal(switched.hysteresis(), cpu.hysteresis()));
  EXPECT_TRUE(equal(switched.hysteresis_binary(), cpu.hysteresis_binary()));
  EXPECT_EQ(switched.hysteresis_edgels(), cpu.hysteresis_edgels());

  // Over the image's own range, as a caller estimates a threshold; over ones that leave values outside; and with more
  // bins than the device takes.
  const int max = static_cast<int>(cpu.magnitudeMax());
  const int range = max < std::numeric_limits<int>::max() ? max + 1 : max;
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 256, float>(range));
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 512, float>(max / 3 + 1));
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 256, double>(range));
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 4096, float>(range));
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 8192, float>(range));
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 256, float>(range, range / 4));
  expect_equal_threshold(switched, cpu, ThresholdOtsu<int, 256, double>(range / 2 + 1, range / 8));

  const lsfm::FilterResults results = switched.results();
  const lsfm::FilterResults expected = cpu.results();
  ASSERT_EQ(results.size(), expected.size());
  for (const auto& [name, result] : expected) {
    ASSERT_EQ(results.count(name), 1U) << name;
    EXPECT_TRUE(equal(results.at(name).data, result.data)) << name;
    EXPECT_EQ(results.at(name).range.lower, result.range.lower) << name;
    EXPECT_EQ(results.at(name).range.upper, result.range.upper) << name;
  }
}

template <class CPU>
void expect_cpu_mode_equals_cpu() {
  SwitchedEdgeSource<CPU> edges;
  edges.policy(policy_of(BackendMode::kCpu), context_of(true));
  const cv::Mat img = test_image();
  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu);
  EXPECT_FALSE(edges.seeds().empty());
  expect_equals_cpu(edges, img);
}

TEST(SwitchedEdgeSource, CpuModeEqualsTheCpuSource) {
  expect_cpu_mode_equals_cpu<Sobel8>();
  expect_cpu_mode_equals_cpu<Sobel4>();
  expect_cpu_mode_equals_cpu<Scharr8>();
  expect_cpu_mode_equals_cpu<SobelDouble>();
}

TEST(SwitchedEdgeSource, KeepsTheOptionsConstantsAndConstructorsOfTheCpuSource) {
  EXPECT_EQ(SwitchedEdgeSource<Sobel8>::NUM_DIR, 8);
  EXPECT_EQ(SwitchedEdgeSource<Sobel4>::NUM_DIR, 4);

  SwitchedEdgeSource<Sobel8> edges({NV("nms_th_low", 0.02), NV("nms_th_high", 0.05), NV("grad_kernel_size", 5)});
  EXPECT_EQ(edges.pixelExtractor().thresholdLow(), 0.02);
  EXPECT_EQ(edges.pixelExtractor().thresholdHigh(), 0.05);
  EXPECT_EQ(edges.value("grad_kernel_size").getInt(), 5);
  EXPECT_EQ(edges.name(), "switched_" + Sobel8().name());
  EXPECT_EQ(edges.values().size(), Sobel8().values().size());
}

TEST(SwitchedEdgeSource, IsOnTheCpuBeforeTheFirstImage) {
  const SwitchedEdgeSource<Sobel8> edges;
  EXPECT_EQ(edges.backend(), Backend::kCpu);
  EXPECT_FALSE(edges.choice().reason.empty());
  EXPECT_TRUE(edges.seeds().empty());
  EXPECT_EQ(edges.policy().mode, BackendMode::kAuto);
}

TEST(SwitchedEdgeSource, AutoFollowsTheCalibrationOfItsOperation) {
  // Below the default threshold only a calibration of exactly this operation asks for the device. Without a device
  // the choice then fails or finds no CUDA, which the reason tells apart from an image that is too small.
  const cv::Mat img = test_image();
  lsfm::Calibration calibration;
  calibration.set_samples("edges.sobel.5", {{100, 2.0, 1.0}, {1000, 20.0, 1.0}});
  BackendContext context = context_of(true);
  context.calibration = &calibration;

  SwitchedEdgeSource<Sobel8> edges({NV("grad_kernel_size", 3), NV("nms_border", 1)});
  edges.policy(policy_of(BackendMode::kAuto), context);
  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu);
  const std::string too_small = edges.choice().reason;

  edges.value("grad_kernel_size", 5);
  edges.process(img);
  EXPECT_NE(edges.choice().reason, too_small);
  expect_equals_cpu(edges, img);
}

/// Expect mode cuda to run an image on the CPU for a reason that names the cause, with the CPU source's results.
template <class CPU>
void expect_stays_on_cpu(SwitchedEdgeSource<CPU>& edges, const cv::Mat& img, const std::string& cause) {
  edges.policy(policy_of(BackendMode::kCuda), context_of(true));
  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu) << cause;
  EXPECT_NE(edges.choice().reason.find(cause), std::string::npos) << edges.choice().reason;
  expect_equals_cpu(edges, img);
}

TEST(SwitchedEdgeSource, WhatTheDeviceCannotDoEquallyStaysOnTheCpu) {
  const cv::Mat img = test_image();
  for (const int kernel_size : {9, 11, 31}) {
    SwitchedEdgeSource<Sobel8> edges({NV("grad_kernel_size", kernel_size), NV("nms_border", 1)});
    expect_stays_on_cpu(edges, img, "halfway between two whole numbers");
  }
  {
    SwitchedEdgeSource<Gauss8> edges({NV("grad_kernel_size", 15), NV("grad_scale", 20000), NV("nms_border", 1)});
    expect_stays_on_cpu(edges, img, "the derivative's response");
  }
  {
    SwitchedEdgeSource<Sobel8> edges(true);
    expect_stays_on_cpu(edges, img, "es_use_dir");
  }
  {
    SwitchedEdgeSource<Sobel8> edges;
    expect_stays_on_cpu(edges, img(cv::Rect(5, 5, 80, 60)), "region");
  }
  {
    SwitchedEdgeSource<Sobel8> edges({NV("grad_kernel_size", 7), NV("nms_border", 1)});
    expect_stays_on_cpu(edges, img.colRange(60, 63).clone(), "reach of 3");
  }
  {
    SwitchedEdgeSource<Gauss8> edges({NV("grad_kernel_size", 33), NV("nms_border", 1)});
    edges.policy(policy_of(BackendMode::kCuda), context_of(true));
    edges.process(img);
    EXPECT_EQ(edges.backend(), Backend::kCpu);
    EXPECT_NE(edges.choice().reason.find("33 taps"), std::string::npos) << edges.choice().reason;
  }
}

TEST(SwitchedEdgeSource, AnImageTheDeviceCannotUseIsNamed) {
  lsfm::detail::EdgeStage stage;
  stage.policy(policy_of(BackendMode::kCuda), context_of(true));
  lsfm::detail::EdgeRequest request;
  request.derivative = "sobel";
  request.derivative_kernel = lsfm::SobelDerivative<uchar, short>(3).derivativeKernel();
  request.smoothing_kernel = lsfm::SobelDerivative<uchar, short>(3).smoothingKernel();
  request.border = 10;
  EXPECT_FALSE(stage.process(test_image(20, 60), request));
  EXPECT_NE(stage.choice().reason.find("no pixel"), std::string::npos) << stage.choice().reason;
  request.border = 1;
  EXPECT_FALSE(stage.process(cv::Mat(20, 60, CV_16SC1, cv::Scalar(0)), request));
  EXPECT_NE(stage.choice().reason.find("8-bit"), std::string::npos) << stage.choice().reason;
  EXPECT_FALSE(stage.process(cv::Mat(), request));
  EXPECT_NE(stage.choice().reason.find("non-empty"), std::string::npos) << stage.choice().reason;
}

TEST(SwitchedEdgeSource, ABorderThatLeavesNoPixelRunsOnTheCpu) {
  const cv::Mat img = test_image();
  // The smallest border that leaves no pixel, and one that reaches beyond the image.
  for (const int border : {(img.rows + 1) / 2, 1000}) {
    SCOPED_TRACE(border);
    SwitchedEdgeSource<Sobel8> edges({NV("nms_border", border)});
    expect_stays_on_cpu(edges, img, "nms_border leaves no pixel");
    EXPECT_TRUE(edges.seeds().empty());
  }
}

TEST(SwitchedEdgeSource, ABorderBelowOneIsNoReasonForTheCpu) {
  const cv::Mat img = test_image();
  for (const int border : {-1, 0}) {
    SCOPED_TRACE(border);
    SwitchedEdgeSource<Sobel8> edges({NV("nms_border", border)});
    edges.policy(policy_of(BackendMode::kCuda), context_of(true));
    edges.process(img);
    EXPECT_EQ(edges.choice().reason.find("nms_border"), std::string::npos) << edges.choice().reason;
    expect_equals_cpu(edges, img);
    for (const int direction_options : {0, 1}) {
      SwitchedEdgeSource<Simple8> crossings({NV("nms_border", border), NV("es_dir_ops", direction_options)});
      crossings.policy(policy_of(BackendMode::kCuda), context_of(true));
      crossings.process(img);
      EXPECT_EQ(crossings.choice().reason.find("nms_border"), std::string::npos) << crossings.choice().reason;
      expect_equals_cpu(crossings, img);
    }
  }
}

TEST(SwitchedEdgeSource, ADeviceThatFailsFallsBackToTheCpu) {
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 99;
  SwitchedEdgeSource<Sobel8> edges;
  edges.policy(policy, context_of(true));
  const cv::Mat img = test_image();
  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu);
#if defined(LSFM_WITH_CUDA)
  EXPECT_NE(edges.choice().reason.find("the device failed"), std::string::npos) << edges.choice().reason;
#else
  EXPECT_NE(edges.choice().reason.find("no CUDA edge source"), std::string::npos) << edges.choice().reason;
#endif
  expect_equals_cpu(edges, img);
}

TEST(SwitchedLaplaceSource, CpuModeEqualsTheCpuSource) {
  expect_cpu_mode_equals_cpu<Simple8>();
  expect_cpu_mode_equals_cpu<Simple4>();
  expect_cpu_mode_equals_cpu<SimpleFirst>();
  expect_cpu_mode_equals_cpu<SimpleDouble>();
  expect_cpu_mode_equals_cpu<OpenCv8>();
}

TEST(SwitchedLaplaceSource, KeepsTheOptionsConstantsAndConstructorsOfTheCpuSource) {
  EXPECT_EQ(SwitchedEdgeSource<Simple8>::NUM_DIR, 8);
  EXPECT_EQ(SwitchedEdgeSource<Simple4>::NUM_DIR, 4);
  const SwitchedEdgeSource<LoG8> edges({NV("es_dir_ops", 1), NV("grad_kernel_size", 7), NV("nms_th_low", 0.02)});
  EXPECT_EQ(edges.laplaceFilter().kernelSize(), 7);
  EXPECT_EQ(edges.pixelExtractor().thresholdLow(), 0.02);
  EXPECT_EQ(edges.name(), "switched_" + LoG8().name());
  EXPECT_EQ(edges.values().size(), LoG8().values().size());
  EXPECT_EQ(lsfm::SwitchedLaplaceEdgeSource<float>(lsfm::ESDO_GXGY).valueDirOps().getInt(), 1);
}

TEST(SwitchedLaplaceSource, AutoFollowsTheCalibrationOfItsOperation) {
  const cv::Mat img = test_image();
  lsfm::Calibration calibration;
  calibration.set_samples("edges.sobel.3.laplace.3", {{100, 2.0, 1.0}, {1000, 20.0, 1.0}});
  BackendContext context = context_of(true);
  context.calibration = &calibration;

  SwitchedEdgeSource<Simple8> edges;
  edges.policy(policy_of(BackendMode::kAuto), context);
  edges.responseFilter().value("grad_kernel_size", 5);
  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu);
  const std::string too_small = edges.choice().reason;

  edges.responseFilter().value("grad_kernel_size", 3);
  edges.process(img);
  EXPECT_NE(edges.choice().reason, too_small);
  expect_equals_cpu(edges, img);
}

TEST(SwitchedLaplaceSource, WhatTheDeviceCannotDoEquallyStaysOnTheCpu) {
  const cv::Mat img = test_image();
  {
    SwitchedEdgeSource<Simple8> edges;
    edges.responseFilter().value("grad_kernel_size", 9);
    expect_stays_on_cpu(edges, img, "halfway between two whole numbers");
  }
  {
    SwitchedEdgeSource<Simple8> edges(lsfm::ESDO_DIR);
    expect_stays_on_cpu(edges, img, "es_dir_ops");
  }
  {
    SwitchedEdgeSource<LoG8> edges({NV("grad_kernel_size", 13), NV("grad_kernel_scale", 20)});
    expect_stays_on_cpu(edges, img, "13x13");
  }
  {
    SwitchedEdgeSource<LoG8> edges(
        {NV("grad_kernel_size", 11), NV("grad_kernel_spacing", 0.35), NV("grad_kernel_scale", 30000)});
    expect_stays_on_cpu(edges, img, "the Laplacian's response");
  }
  {
    SwitchedEdgeSource<LoG8> edges({NV("grad_kernel_size", 11), NV("grad_kernel_scale", 20)});
    expect_stays_on_cpu(edges, img.colRange(60, 65).clone(), "reach of 5");
  }
  {
    SwitchedEdgeSource<Simple8> edges;
    expect_stays_on_cpu(edges, img(cv::Rect(5, 5, 80, 60)), "region");
  }
}

TEST(SwitchedLaplaceSource, FollowsTheSizeFromWhichOpenCvRounds) {
  // Without SSE3 the CPU's filter turns to a DFT from fewer weights on.
  const bool optimized = cv::useOptimized();
  cv::setUseOptimized(false);
  SwitchedEdgeSource<LoG8> edges({NV("grad_kernel_size", 9), NV("grad_kernel_scale", 20)});
  expect_stays_on_cpu(edges, test_image(), "9x9");
  cv::setUseOptimized(optimized);
}

TEST(SwitchedEdgeSource, TakesDerivativesWhoseSumsAreExact) {
  lsfm::detail::EdgeStage stage;
  stage.policy(policy_of(BackendMode::kCuda), context_of(true));
  lsfm::detail::EdgeRequest request;
  request.derivative = "test";
  request.derivative_kernel = (cv::Mat_<short>(1, 3) << -1, 0, 1);
  for (const bool crossing : {false, true}) {
    SCOPED_TRACE(crossing);
    if (crossing) {
      request.crossing.emplace();
      request.crossing->laplace = "laplace";
      request.crossing->kernel = Laplace3().kernel();
    }
    // Responses of up to 2^24 - 1 and of 255 more.
    request.smoothing_kernel = (cv::Mat_<short>(1, 3) << 32767, 259, 32767);
    static_cast<void>(stage.process(test_image(), request));
    EXPECT_EQ(stage.choice().reason.find("response"), std::string::npos) << stage.choice().reason;
    request.smoothing_kernel = (cv::Mat_<short>(1, 3) << 32767, 260, 32767);
    EXPECT_FALSE(stage.process(test_image(), request));
    EXPECT_NE(stage.choice().reason.find("derivative's response"), std::string::npos) << stage.choice().reason;
  }
}

TEST(SwitchedEdgeSource, TakesFractionsThatNoResponseBringsNearTheMiddle) {
  lsfm::detail::EdgeStage stage;
  stage.policy(policy_of(BackendMode::kCuda), context_of(true));
  lsfm::detail::EdgeRequest request;
  request.derivative = "test";
  const auto rounds_on_cpu = [&](const cv::Mat& derivative, const cv::Mat& smoothing) {
    request.derivative_kernel = derivative;
    request.smoothing_kernel = smoothing;
    static_cast<void>(stage.process(test_image(), request));
    return stage.choice().reason.find("halfway between two whole numbers") != std::string::npos;
  };
  const lsfm::SobelDerivative<uchar, short> sobel7(7);
  EXPECT_FALSE(rounds_on_cpu(sobel7.derivativeKernel(), sobel7.smoothingKernel()));
  const lsfm::SobelDerivative<uchar, short> sobel5(5);
  EXPECT_FALSE(rounds_on_cpu(sobel5.derivativeKernel(), sobel5.smoothingKernel()));

  const cv::Mat derivative = (cv::Mat_<float>(1, 3) << -1.F, 0.F, 1.F);
  // Thirds stay a sixth away from the middle; halves lie on it, and 0.4 is no whole multiple of 0.25.
  EXPECT_FALSE(rounds_on_cpu(derivative, (cv::Mat_<float>(1, 3) << 1.F / 3, 2.F / 3, 1.F / 3)));
  EXPECT_TRUE(rounds_on_cpu(derivative, (cv::Mat_<float>(1, 3) << 0.5F, 1.F, 0.5F)));
  EXPECT_TRUE(rounds_on_cpu(derivative, (cv::Mat_<float>(1, 3) << 0.25F, 0.4F, 0.25F)));
  // Whole weights in `float` are exact, and a smoothing a little off a fifth is not on the grid.
  EXPECT_FALSE(rounds_on_cpu(derivative, (cv::Mat_<float>(1, 3) << 2.F, 4.F, 2.F)));
  EXPECT_TRUE(rounds_on_cpu(sobel7.derivativeKernel(), cv::Mat(sobel7.smoothingKernel() * (0.20003 / 0.2))));
  // Steps of 1/9999 come too close to the middle for the error of the sums.
  EXPECT_TRUE(rounds_on_cpu(derivative, (cv::Mat_<float>(1, 3) << 1.F / 9999, 1.F, 1.F / 9999)));
}

TEST(SwitchedLaplaceSource, ABorderThatLeavesNoPixelRunsOnTheCpu) {
  const cv::Mat img = test_image();
  // Between neighbors the search leaves 2 pixels below and to the right, whatever the border.
  for (const auto& [border, direction_options, side] :
       std::vector<std::tuple<int, int, int>>{{1, 0, 3}, {1, 1, 2}, {2, 0, 4}, {1000, 0, 97}, {1000, 1, 97}}) {
    SCOPED_TRACE(std::to_string(border) + " es_dir_ops " + std::to_string(direction_options));
    SwitchedEdgeSource<Simple8> edges({NV("nms_border", border), NV("es_dir_ops", direction_options)});
    expect_stays_on_cpu(edges, img(cv::Rect(20, 0, side, side)).clone(), "nms_border leaves no pixel");
    EXPECT_TRUE(edges.seeds().empty());
  }
}

TEST(SwitchedLaplaceSource, ADeviceThatFailsFallsBackToTheCpu) {
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 99;
  SwitchedEdgeSource<Simple8> edges;
  edges.policy(policy, context_of(true));
  const cv::Mat img = test_image();
  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu);
  expect_equals_cpu(edges, img);
}

TEST(SwitchedLaplaceSource, TheHostRoundsTheLengthOfAGradientAsTheDeviceDoes) {
  // The device takes the correctly rounded length. Where the host's std::hypot is another one, the direction of a
  // gradient next to a boundary could differ. The convergents of tan(22.5 degrees) and tan(30 degrees) come closest.
  const auto expect_rounded = [](int x, int y) {
    const double exact = std::sqrt(static_cast<double>(x) * x + static_cast<double>(y) * y);
    EXPECT_EQ(std::hypot(static_cast<float>(x), static_cast<float>(y)), static_cast<float>(exact)) << x << " " << y;
  };
  for (const auto& [y, x] : std::vector<std::pair<int, int>>{{1, 2},
                                                             {5, 12},
                                                             {29, 70},
                                                             {169, 408},
                                                             {985, 2378},
                                                             {5741, 13860},
                                                             {4, 7},
                                                             {56, 97},
                                                             {780, 1351},
                                                             {10864, 18817}}) {
    for (int step = 1; step * x < 32768; step *= 2) expect_rounded(step * x, step * y);
  }
  cv::RNG rng(7);
  for (int i = 0; i < 100000; ++i) expect_rounded(rng.uniform(-32768, 32768), rng.uniform(-32768, 32768));
}

/// A spiral whose contour winds four times around the center, too weak for a seed but for its outer end, and next to
/// it a bar that is weak all along.
cv::Mat winding_image() {
  cv::Mat img(260, 300, CV_8UC1, cv::Scalar(100));
  constexpr double kWeak = 112.0;
  constexpr int kSteps = 1440;
  const auto point = [](int step) {
    const double angle = step * CV_PI / 180.0;
    const double radius = 15.0 + step * 100.0 / kSteps;
    return cv::Point(cvRound(125.0 + radius * std::cos(angle)), cvRound(130.0 + radius * std::sin(angle)));
  };
  for (int step = 1; step < kSteps; ++step) {
    // The last quarter turn brightens little by little, so the contour has no gap.
    const double value = kWeak + std::max(0, step - kSteps + 90);
    cv::line(img, point(step - 1), point(step), cv::Scalar(value), 9);
  }
  cv::rectangle(img, cv::Rect(260, 20, 20, 200), cv::Scalar(kWeak), cv::FILLED);
  cv::GaussianBlur(img, img, cv::Size(7, 7), 1.5);
  return img;
}

/// Expect a source to link the winding edge, to drop the weak one and to equal the CPU source.
void expect_links_the_winding_edge(SwitchedEdgeSource<Sobel8>& edges) {
  edges.value({NV("nms_th_low", 0.01), NV("nms_th_high", 0.1)});
  const cv::Mat img = winding_image();
  edges.process(img);
  ASSERT_FALSE(edges.seeds().empty());
  const lsfm::EdgeSourceI& source = edges;
  const cv::Mat linked = source.hysteresis();
  const cv::Rect winding(0, 0, 252, img.rows);
  const cv::Rect weak(252, 0, img.cols - 252, img.rows);
  EXPECT_GT(cv::countNonZero(linked(winding) >= 0), 1000);
  EXPECT_TRUE(equal(linked(winding), edges.directionMap()(winding)));
  EXPECT_GT(cv::countNonZero(edges.directionMap()(weak) >= 0), 200);
  EXPECT_EQ(cv::countNonZero(linked(weak) >= 0), 0);

  // Both maps link the same pixels, also those of direction 0 that are no seeds.
  cv::Mat no_seed(img.size(), CV_8UC1, cv::Scalar(255));
  for (const auto seed : edges.seeds()) no_seed.at<uchar>(static_cast<int>(seed)) = 0;
  EXPECT_GT(cv::countNonZero((linked == 0) & no_seed), 0);
  EXPECT_EQ(cv::countNonZero((source.hysteresis_binary() == 1) != (linked >= 0)), 0);
  expect_equals_cpu(edges, img);
}

TEST(SwitchedEdgeSource, LinksAWeakEdgeToItsSeedOnTheCpu) {
  SwitchedEdgeSource<Sobel8> edges;
  edges.policy(policy_of(BackendMode::kCpu));
  expect_links_the_winding_edge(edges);
}

TEST(SwitchedEdgeSource, AStageWithoutADeviceLeavesTheWorkToTheCpu) {
  const lsfm::detail::EdgeStage stage;
  cv::Mat linked;
  std::vector<std::size_t> bins(256);
  std::vector<int> tops;
  EXPECT_FALSE(stage.hysteresis(linked));
  EXPECT_FALSE(stage.hysteresis_binary(linked));
  EXPECT_FALSE(stage.histogram(0.0, 1.0, true, bins, tops));
}

/// An image with lines a detector finds, large enough for the vote thresholds of the Hough transforms.
cv::Mat line_image() {
  cv::Mat img(240, 320, CV_8UC1, cv::Scalar(20));
  cv::rectangle(img, cv::Rect(40, 40, 230, 150), cv::Scalar(200), cv::FILLED);
  cv::line(img, cv::Point(60, 60), cv::Point(250, 170), cv::Scalar(90), 3);
  cv::GaussianBlur(img, img, cv::Size(3, 3), 0.8);
  return img;
}

/// Expect a detector on the switched source to find the segments it finds on its default source.
template <class SWITCHED, class DEFAULT>
void expect_same_segments(SWITCHED& switched, DEFAULT& cpu, Backend backend) {
  const cv::Mat img = line_image();
  switched.detect(img);
  cpu.detect(img);
  EXPECT_EQ(switched.edgeSource().backend(), backend) << switched.edgeSource().choice().reason;
  ASSERT_FALSE(cpu.lineSegments().empty());
  ASSERT_EQ(switched.lineSegments().size(), cpu.lineSegments().size());
  for (std::size_t i = 0; i < cpu.lineSegments().size(); ++i) {
    EXPECT_EQ(switched.lineSegments()[i].startPoint(), cpu.lineSegments()[i].startPoint()) << i;
    EXPECT_EQ(switched.lineSegments()[i].endPoint(), cpu.lineSegments()[i].endPoint()) << i;
  }
}

/// Run every detector whose edge source is a template argument in a mode, and expect its default source's segments.
void expect_detectors_match(BackendMode mode, Backend backend) {
  using lsfm::Vec2;
  using lsfm::Vec2i;
  const auto prepare = [mode](auto& detector) { detector.edgeSource().policy(policy_of(mode)); };
  {
    lsfm::LsdEL<float> cpu;
    lsfm::LsdEL<float, Vec2, Vec2i, SwitchedSobelEdgeSource<float>> switched;
    prepare(switched);
    expect_same_segments(switched, cpu, backend);
  }
  {
    lsfm::LsdEP<float> cpu;
    lsfm::LsdEP<float, Vec2, true, Vec2i, SwitchedSobelEdgeSource<float>> switched;
    prepare(switched);
    expect_same_segments(switched, cpu, backend);
  }
  {
    lsfm::LsdHoughP<float> cpu(0.004F, 0.012F, 1.5, CV_PI / 180, 50);
    lsfm::LsdHoughP<float, Vec2, SwitchedSobelEdgeSource<float>> switched(0.004F, 0.012F, 1.5, CV_PI / 180, 50);
    prepare(switched);
    // OpenCV's transform draws from a generator of its own that starts anew per call.
    expect_same_segments(switched, cpu, backend);
  }
  {
    using Switched4 = SwitchedSobelEdgeSource<float, FastNMS4<short, int, float>>;
    lsfm::LsdHough<float> cpu;
    lsfm::LsdHough<float, Vec2, Vec2i, lsfm::LineTracer<float, Vec2, Vec2i, 4>, lsfm::PixelEstimator<float, Vec2i>,
                   lsfm::FitLine<lsfm::EigenFit<float, Vec2i>>, Switched4>
        switched;
    prepare(switched);
    expect_same_segments(switched, cpu, backend);
  }
}

/// Run a detector on the zero crossings of a Laplacian and expect the segments it finds on the CPU's source.
void expect_laplace_detector_matches(BackendMode mode, Backend backend) {
  using lsfm::Vec2;
  using lsfm::Vec2i;
  for (const int direction_options : {0, 1}) {
    SCOPED_TRACE(direction_options);
    lsfm::LsdEL<float, Vec2, Vec2i, Simple8> cpu;
    lsfm::LsdEL<float, Vec2, Vec2i, lsfm::SwitchedLaplaceEdgeSource<float>> switched;
    cpu.edgeSource().value("es_dir_ops", direction_options);
    switched.edgeSource().value("es_dir_ops", direction_options);
    switched.edgeSource().policy(policy_of(mode));
    expect_same_segments(switched, cpu, backend);
  }
}

TEST(SwitchedEdgeSourceDetectors, FindTheSameSegmentsOnZeroCrossingsOnTheCpu) {
  expect_laplace_detector_matches(BackendMode::kCpu, Backend::kCpu);
}

TEST(SwitchedEdgeSourceDetectors, FindTheSameSegmentsOnTheCpu) {
  expect_detectors_match(BackendMode::kCpu, Backend::kCpu);
}

#if defined(LSFM_WITH_CUDA)

/// The cases that need a device: they skip without one, and fail where the job says there must be one.
class SwitchedEdgeSourceOnDevice : public ::testing::Test {
 protected:
  void SetUp() override {
    if (lsfm::cuda_available(0)) return;
    if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
      FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    }
    GTEST_SKIP() << "no CUDA device";
  }

  /// A device that fails after `process` leaves the work to the CPU, whose results are right: only the warning tells.
  void TearDown() override { EXPECT_EQ(warnings_.str(), ""); }

  /// A context with a usable device that warns into this case's record.
  BackendContext context() {
    BackendContext context = context_of(true);
    context.warner = &warner_;
    return context;
  }

  std::ostringstream warnings_{};
  lsfm::OnceWarner warner_{warnings_};

  /// Process an image on the device and compare every result with the CPU source's. The caller sets the policy once
  /// per source, since setting it drops the device state that images share.
  template <class CPU>
  static void expect_device_equals_cpu(SwitchedEdgeSource<CPU>& edges, const cv::Mat& img) {
    edges.process(img);
    ASSERT_EQ(edges.backend(), Backend::kCuda) << edges.choice().reason;
    expect_equals_cpu(edges, img);
  }

  /// The same over thresholds and borders.
  template <class CPU>
  void expect_device_equals_cpu_for_all_options(int kernel_size) {
    SwitchedEdgeSource<CPU> edges;
    edges.policy(policy_of(BackendMode::kCuda), context());
    if (kernel_size > 0) edges.value("grad_kernel_size", kernel_size);
    for (const auto& [low, high] : std::vector<std::pair<double, double>>{
             {0.004, 0.012}, {0.0, 0.0}, {0.05, 0.05}, {0.1, 0.02}, {0.3, 0.9}, {1.2, 1.2}}) {
      for (const int border : {-1, 0, 1, 3}) {
        SCOPED_TRACE(edges.name() + " " + std::to_string(kernel_size) + " " + std::to_string(low) + " " +
                     std::to_string(high) + " border " + std::to_string(border));
        edges.value({NV("nms_th_low", low), NV("nms_th_high", high), NV("nms_border", border)});
        expect_device_equals_cpu(edges, test_image());
      }
    }
  }

  /// The same for zero crossings, over where they are searched too.
  template <class CPU>
  void expect_crossings_equal_cpu_for_all_options(const lsfm::ValueManager::NameValueVector& filter = {}) {
    SwitchedEdgeSource<CPU> edges;
    edges.policy(policy_of(BackendMode::kCuda), context());
    edges.value(filter);
    for (const auto& [low, high] :
         std::vector<std::pair<double, double>>{{0.004, 0.012}, {0.0, 0.0}, {0.05, 0.05}, {0.1, 0.02}, {0.3, 0.9}}) {
      for (const int border : {-1, 0, 1, 2, 3}) {
        for (const int direction_options : {0, 1}) {
          SCOPED_TRACE(edges.name() + " " + std::to_string(low) + " " + std::to_string(high) + " border " +
                       std::to_string(border) + " es_dir_ops " + std::to_string(direction_options));
          edges.value({NV("nms_th_low", low), NV("nms_th_high", high), NV("nms_border", border),
                       NV("es_dir_ops", direction_options)});
          expect_device_equals_cpu(edges, test_image());
        }
      }
    }
  }
};

TEST_F(SwitchedEdgeSourceOnDevice, FindsTheZeroCrossingsOfTheCpuSource) {
  expect_crossings_equal_cpu_for_all_options<Simple8>();
  expect_crossings_equal_cpu_for_all_options<Simple4>();
  expect_crossings_equal_cpu_for_all_options<SimpleFirst>();
  expect_crossings_equal_cpu_for_all_options<SimpleDouble>();
  expect_crossings_equal_cpu_for_all_options<SimpleMixed>();
  for (const int size : {1, 3, 5, 9}) {
    expect_crossings_equal_cpu_for_all_options<OpenCv8>({NV("grad_kernel_size", size)});
  }
  expect_crossings_equal_cpu_for_all_options<OpenCv4>();
  for (const int size : {5, 11}) {
    expect_crossings_equal_cpu_for_all_options<LoG8>({NV("grad_kernel_size", size), NV("grad_kernel_scale", 50)});
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, FindsZeroCrossingsWhileTheImageSizeChanges) {
  SwitchedEdgeSource<Simple8> edges;
  edges.policy(policy_of(BackendMode::kCuda), context());
  for (const cv::Size size : {cv::Size(131, 97), cv::Size(1920, 1080), cv::Size(33, 9), cv::Size(32, 8), cv::Size(5, 5),
                              cv::Size(5, 400), cv::Size(400, 5), cv::Size(640, 480)}) {
    cv::Mat img(size, CV_8UC1);
    cv::RNG rng(5);
    rng.fill(img, cv::RNG::UNIFORM, 0, 256);
    for (const int direction_options : {0, 1}) {
      SCOPED_TRACE(std::to_string(size.width) + "x" + std::to_string(size.height) + " es_dir_ops " +
                   std::to_string(direction_options));
      edges.value("es_dir_ops", direction_options);
      expect_device_equals_cpu(edges, img);
    }
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, SettlesZeroCrossingsThatDependOnEachOther) {
  // In a checkerboard of single pixels the crossing of each pixel takes the next one, so each decision waits for all
  // before it in its row; with a step in the contrast the chains turn down as well.
  cv::Mat checkers(120, 700, CV_8UC1);
  cv::Mat growing(120, 700, CV_8UC1);
  for (int row = 0; row < checkers.rows; ++row) {
    for (int col = 0; col < checkers.cols; ++col) {
      const bool bright = (row + col) % 2 == 0;
      checkers.at<uchar>(row, col) = bright ? 255 : 0;
      growing.at<uchar>(row, col) = cv::saturate_cast<uchar>(bright ? 128 + (col / 7 + row) % 120 : 100 - row / 2);
    }
  }
  for (const cv::Mat& img :
       {checkers, growing, cv::Mat(checkers.t()), cv::Mat(growing.t()), cv::Mat(64, 80, CV_8UC1, cv::Scalar(77))}) {
    SwitchedEdgeSource<Simple8> simple({NV("nms_th_low", 0.0), NV("nms_th_high", 0.0)});
    simple.policy(policy_of(BackendMode::kCuda), context());
    expect_device_equals_cpu(simple, img);
    // Responses that saturate, so a crossing's step is larger than a `short` holds.
    SwitchedEdgeSource<OpenCv8> large({NV("grad_kernel_size", 9), NV("nms_th_low", 0.0), NV("nms_th_high", 0.0)});
    large.policy(policy_of(BackendMode::kCuda), context());
    expect_device_equals_cpu(large, img);
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, FindsZeroCrossingsAlongAWiderGradient) {
  SwitchedEdgeSource<Simple8> edges(lsfm::ESDO_GXGY);
  edges.policy(policy_of(BackendMode::kCuda), context());
  for (const int kernel_size : {5, 7, 3}) {
    SCOPED_TRACE(kernel_size);
    edges.responseFilter().value("grad_kernel_size", kernel_size);
    expect_device_equals_cpu(edges, test_image());
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, KeepsTheZeroCrossingsWhenThePolicyChanges) {
  SwitchedEdgeSource<Simple8> edges;
  const cv::Mat img = test_image();
  edges.policy(policy_of(BackendMode::kCuda), context());
  edges.process(img);
  ASSERT_EQ(edges.backend(), Backend::kCuda) << edges.choice().reason;
  edges.policy(policy_of(BackendMode::kCpu));
  EXPECT_EQ(edges.backend(), Backend::kCuda);
  expect_equals_cpu(edges, img);
}

TEST_F(SwitchedEdgeSourceOnDevice, ALaplaceDetectorFindsTheSameSegments) {
  expect_laplace_detector_matches(BackendMode::kCuda, Backend::kCuda);
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceForEveryKernelAndSuppression) {
  expect_device_equals_cpu_for_all_options<Sobel8>(3);
  expect_device_equals_cpu_for_all_options<Sobel8>(5);
  expect_device_equals_cpu_for_all_options<Sobel8>(7);
  expect_device_equals_cpu_for_all_options<Sobel4>(3);
  expect_device_equals_cpu_for_all_options<Sobel4>(5);
  expect_device_equals_cpu_for_all_options<Sobel4>(7);
  expect_device_equals_cpu_for_all_options<Scharr8>(0);
  expect_device_equals_cpu_for_all_options<SobelDouble>(3);
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceWhileTheImageSizeChanges) {
  SwitchedEdgeSource<Sobel8> edges;
  edges.policy(policy_of(BackendMode::kCuda), context());
  for (const cv::Size size : {cv::Size(131, 97), cv::Size(1920, 1080), cv::Size(33, 9), cv::Size(32, 8), cv::Size(3, 3),
                              cv::Size(5, 400), cv::Size(400, 5), cv::Size(640, 480)}) {
    SCOPED_TRACE(size);
    // Below 16 pixels the shapes of test_image leave the image, so small ones are noise.
    cv::Mat img(size, CV_8UC1);
    cv::RNG rng(5);
    rng.fill(img, cv::RNG::UNIFORM, 0, 256);
    expect_device_equals_cpu(edges, img);
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceWhileTheKernelChanges) {
  SwitchedEdgeSource<Sobel8> edges;
  edges.policy(policy_of(BackendMode::kCuda), context());
  for (const int kernel_size : {3, 5, 3}) {
    SCOPED_TRACE(kernel_size);
    edges.value("grad_kernel_size", kernel_size);
    expect_device_equals_cpu(edges, test_image());
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceForAGaussian) {
  // The CPU class's default scale of 1 rounds this kernel to nearly nothing; at 100 its response can exceed `short`.
  for (const int scale : {49, 100}) {
    SCOPED_TRACE(scale);
    SwitchedEdgeSource<Gauss8> edges({NV("grad_kernel_size", 7), NV("grad_scale", scale)});
    edges.policy(policy_of(BackendMode::kCuda), context());
    expect_device_equals_cpu(edges, test_image());
    EXPECT_FALSE(edges.seeds().empty());
  }
}

/// A square on its corner, white on black: edges of full contrast on every diagonal.
cv::Mat diamond_image() {
  cv::Mat img(90, 100, CV_8UC1, cv::Scalar(0));
  for (int row = 0; row < img.rows; ++row) {
    for (int col = 0; col < img.cols; ++col) {
      if (std::abs(row - 45) + std::abs(col - 50) < 30) img.at<uchar>(row, col) = 255;
    }
  }
  return img;
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceOnSaturatedDiagonals) {
  const cv::Mat diamond = diamond_image();
  for (const int kernel_size : {7, 9}) {
    SCOPED_TRACE(kernel_size);
    // At this scale the response to a full step is several times what a `short` holds.
    SwitchedEdgeSource<Gauss8> eight({NV("grad_kernel_size", kernel_size), NV("grad_scale", 500)});
    SwitchedEdgeSource<Gauss4> four({NV("grad_kernel_size", kernel_size), NV("grad_scale", 500)});
    eight.policy(policy_of(BackendMode::kCuda), context());
    four.policy(policy_of(BackendMode::kCuda), context());
    for (const cv::Mat& img : {diamond, cv::Mat(255 - diamond)}) {
      expect_device_equals_cpu(eight, img);
      expect_device_equals_cpu(four, img);
      // Both derivatives are -32768 somewhere, and every diagonal has edge pixels.
      EXPECT_EQ(eight.magnitudeMax(), std::numeric_limits<int>::max());
      for (const int direction : {1, 3, 5, 7}) {
        EXPECT_GT(cv::countNonZero(eight.directionMap() == direction), 0) << direction;
      }
    }
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceOnTheDiagonalsOfAScaledSobel) {
  const cv::Mat diamond = diamond_image();
  SwitchedEdgeSource<Sobel8> edges({NV("grad_kernel_size", 7)});
  edges.policy(policy_of(BackendMode::kCuda), context());
  for (const cv::Mat& img : {diamond, cv::Mat(255 - diamond)}) {
    expect_device_equals_cpu(edges, img);
    for (const int direction : {1, 3, 5, 7}) {
      EXPECT_GT(cv::countNonZero(edges.directionMap() == direction), 0) << direction;
    }
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, FindsZeroCrossingsNextToZeros) {
  // Pixels of three gray values close to each other give a Laplacian with many zeros, one or two in a row.
  cv::Mat img(120, 160, CV_8UC1);
  cv::RNG rng(11);
  rng.fill(img, cv::RNG::UNIFORM, 100, 103);
  for (const int direction_options : {0, 1}) {
    SCOPED_TRACE(direction_options);
    SwitchedEdgeSource<Simple8> edges;
    edges.value({NV("nms_th_low", 0.0), NV("nms_th_high", 0.001), NV("es_dir_ops", direction_options)});
    edges.policy(policy_of(BackendMode::kCuda), context());
    expect_device_equals_cpu(edges, img);
    EXPECT_FALSE(edges.seeds().empty());
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, EqualsTheCpuSourceOnEqualNeighborsAndExtremes) {
  // Steps, stripes and a checkerboard give equal magnitudes side by side, where the suppression's strict and
  // non-strict comparisons differ, and the largest responses.
  cv::Mat stripes(64, 80, CV_8UC1);
  cv::Mat checkers(64, 80, CV_8UC1);
  for (int row = 0; row < stripes.rows; ++row) {
    for (int col = 0; col < stripes.cols; ++col) {
      stripes.at<uchar>(row, col) = (col / 4) % 2 == 0 ? 0 : 255;
      checkers.at<uchar>(row, col) = (row / 5 + col / 5) % 2 == 0 ? 0 : 255;
    }
  }
  const cv::Mat flat(64, 80, CV_8UC1, cv::Scalar(77));
  for (const int kernel_size : {3, 5, 7}) {
    SwitchedEdgeSource<Sobel8> eight;
    SwitchedEdgeSource<Sobel4> four;
    eight.value("grad_kernel_size", kernel_size);
    four.value("grad_kernel_size", kernel_size);
    eight.policy(policy_of(BackendMode::kCuda), context());
    four.policy(policy_of(BackendMode::kCuda), context());
    for (const cv::Mat& img : {stripes, cv::Mat(stripes.t()), checkers, flat}) {
      expect_device_equals_cpu(eight, img);
      expect_device_equals_cpu(four, img);
    }
  }
}

TEST_F(SwitchedEdgeSourceOnDevice, KeepsTheResultsWhenThePolicyChanges) {
  SwitchedEdgeSource<Sobel8> edges;
  const cv::Mat img = test_image();
  edges.policy(policy_of(BackendMode::kCuda), context());
  edges.process(img);
  ASSERT_EQ(edges.backend(), Backend::kCuda) << edges.choice().reason;
  edges.policy(policy_of(BackendMode::kCpu));
  EXPECT_EQ(edges.backend(), Backend::kCuda);
  expect_equals_cpu(edges, img);

  edges.process(img);
  EXPECT_EQ(edges.backend(), Backend::kCpu);
  expect_equals_cpu(edges, img);
}

TEST_F(SwitchedEdgeSourceOnDevice, LinksAWeakEdgeToItsSeed) {
  SwitchedEdgeSource<Sobel8> edges;
  edges.policy(policy_of(BackendMode::kCuda), context());
  expect_links_the_winding_edge(edges);
  EXPECT_EQ(edges.backend(), Backend::kCuda) << edges.choice().reason;
}

TEST_F(SwitchedEdgeSourceOnDevice, LinksAndCountsOnTheDevice) {
  // The source would hide a device that fails here behind the CPU, so the stage is asked itself.
  lsfm::detail::EdgeStage stage;
  stage.policy(policy_of(BackendMode::kCuda), context());
  lsfm::detail::EdgeRequest request;
  request.derivative = "sobel";
  request.derivative_kernel = lsfm::SobelDerivative<uchar, short>(3).derivativeKernel();
  request.smoothing_kernel = lsfm::SobelDerivative<uchar, short>(3).smoothingKernel();
  request.low = 1000;
  request.high = 20000;
  const cv::Mat img = test_image();
  ASSERT_TRUE(stage.process(img, request)) << stage.choice().reason;

  cv::Mat linked;
  EXPECT_TRUE(stage.hysteresis(linked));
  EXPECT_EQ(linked.type(), CV_8SC1);
  EXPECT_TRUE(stage.hysteresis_binary(linked));
  EXPECT_EQ(linked.type(), CV_8UC1);
  std::vector<std::size_t> bins(4096);
  std::vector<int> tops;
  EXPECT_TRUE(stage.histogram(0.0, 0.5, true, bins, tops));
  EXPECT_TRUE(stage.histogram(0.0, 0.5, false, bins, tops));
  EXPECT_GT(stage.magnitude_max(), 0.0);

  // What the device does not take, and what is left once another policy dropped it.
  bins.resize(4097);
  EXPECT_FALSE(stage.histogram(0.0, 0.5, true, bins, tops));
  bins.resize(256);
  EXPECT_FALSE(stage.histogram(0.0, std::numeric_limits<double>::infinity(), true, bins, tops));
  const double max = stage.magnitude_max();
  stage.policy(policy_of(BackendMode::kCpu), context());
  EXPECT_FALSE(stage.hysteresis(linked));
  EXPECT_FALSE(stage.histogram(0.0, 0.5, true, bins, tops));
  EXPECT_EQ(stage.magnitude_max(), max);
}

TEST_F(SwitchedEdgeSourceOnDevice, DetectorsFindTheSameSegments) {
  expect_detectors_match(BackendMode::kCuda, Backend::kCuda);
}

#endif

}  // namespace
