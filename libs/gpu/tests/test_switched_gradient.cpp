/// @file test_switched_gradient.cpp
/// @brief Tests of the gradient that follows the backend policy

#include <gpu/environment.hpp>
#include <gpu/gradient.hpp>
#include <imgproc/derivative_gradient.hpp>

#include <gtest/gtest.h>

#include <cmath>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::GradientKind;
using lsfm::GradientSpec;
using lsfm::SwitchedGradient;

cv::Mat test_image(int rows = 61, int cols = 83) {
  cv::Mat img(rows, cols, CV_8UC1);
  cv::RNG rng(7);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);
  cv::circle(img, cv::Point(cols / 2, rows / 2), rows / 4, cv::Scalar(255), cv::FILLED);
  return img;
}

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

BackendContext no_device() {
  BackendContext context;
  context.cuda_usable = false;
  return context;
}

BackendContext usable_device() {
  BackendContext context;
  context.cuda_usable = true;
  return context;
}

GradientSpec spec_of(GradientKind kind, int kernel_size = 3) {
  GradientSpec spec;
  spec.kind = kind;
  spec.kernel_size = kernel_size;
  return spec;
}

int count_different(const cv::Mat& a, const cv::Mat& b) {
  EXPECT_EQ(a.size(), b.size());
  EXPECT_EQ(a.type(), b.type());
  return cv::countNonZero(a.reshape(1) != b.reshape(1));
}

/// @brief Expect the switched gradient's results to equal the CPU class's.
template <class CpuGradient>
void expect_equals_cpu(const SwitchedGradient& switched, CpuGradient& cpu, const cv::Mat& img) {
  cpu.process(img);
  EXPECT_EQ(count_different(switched.gx(), cpu.gx()), 0);
  EXPECT_EQ(count_different(switched.gy(), cpu.gy()), 0);
  EXPECT_EQ(count_different(switched.magnitude(), cpu.magnitude()), 0);
  EXPECT_EQ(count_different(switched.direction(), cpu.direction()), 0);
}

TEST(SwitchedGradient, KindNamesRoundTrip) {
  for (const auto kind : {GradientKind::kSobel, GradientKind::kScharr, GradientKind::kGaussian}) {
    EXPECT_EQ(lsfm::parse_gradient_kind(lsfm::to_string(kind)), kind);
  }
  EXPECT_EQ(lsfm::parse_gradient_kind("SoBeL"), GradientKind::kSobel);
  EXPECT_THROW(static_cast<void>(lsfm::parse_gradient_kind("prewitt")), std::invalid_argument);
}

TEST(SwitchedGradient, OperationNameCarriesTheRealKernelSize) {
  EXPECT_EQ(lsfm::gradient_operation(spec_of(GradientKind::kSobel, 3)), "gradient.sobel.3");
  EXPECT_EQ(lsfm::gradient_operation(spec_of(GradientKind::kSobel, 4)), "gradient.sobel.5");
  EXPECT_EQ(lsfm::gradient_operation(spec_of(GradientKind::kScharr, 9)), "gradient.scharr.3");
  EXPECT_EQ(lsfm::gradient_operation(spec_of(GradientKind::kGaussian, 7)), "gradient.gaussian.7");
}

TEST(SwitchedGradient, GaussianKernelIsNotRoundedToZero) {
  const lsfm::GradientKernels kernels = lsfm::gradient_kernels(spec_of(GradientKind::kGaussian, 7));
  EXPECT_GT(cv::countNonZero(kernels.derivative), 0);
  EXPECT_GT(cv::countNonZero(kernels.smoothing), 0);
}

TEST(SwitchedGradient, CpuPathEqualsTheCpuGradient) {
  const cv::Mat img = test_image();
  {
    SwitchedGradient switched(spec_of(GradientKind::kSobel, 5), policy_of(BackendMode::kCpu), no_device());
    lsfm::DerivativeGradient<uchar, short, float, float, lsfm::SobelDerivative> cpu({{"grad_kernel_size", 5}});
    switched.process(img);
    EXPECT_EQ(switched.backend(), Backend::kCpu);
    EXPECT_FALSE(switched.choice().reason.empty());
    expect_equals_cpu(switched, cpu, img);
  }
  {
    SwitchedGradient switched(spec_of(GradientKind::kScharr), policy_of(BackendMode::kCpu), no_device());
    lsfm::DerivativeGradient<uchar, short, float, float, lsfm::ScharrDerivative> cpu;
    switched.process(img);
    expect_equals_cpu(switched, cpu, img);
  }
  {
    SwitchedGradient switched(spec_of(GradientKind::kGaussian, 7), policy_of(BackendMode::kCpu), no_device());
    lsfm::DerivativeGradient<uchar, short, float, float, lsfm::GaussianDerivative> cpu(
        {{"grad_kernel_size", 7}, {"grad_range", 3.0}, {"grad_scale", 100.0}});
    switched.process(img);
    expect_equals_cpu(switched, cpu, img);
  }
}

TEST(SwitchedGradient, RangesAndNamesFollowTheCpuGradient) {
  SwitchedGradient switched(spec_of(GradientKind::kSobel), policy_of(BackendMode::kCpu), no_device());
  lsfm::DerivativeGradient<uchar, short, float, float, lsfm::SobelDerivative> cpu;
  EXPECT_EQ(switched.magnitudeRange().upper, cpu.magnitudeRange().upper);
  EXPECT_EQ(switched.gradientRange().upper, cpu.gradientRange().upper);
  EXPECT_NEAR(switched.directionRange().upper, static_cast<float>(CV_PI), 1e-6);
  EXPECT_EQ(switched.normType(), lsfm::NormType::NORM_L2);
  EXPECT_EQ(switched.name(), "switched_sobel");
  EXPECT_EQ(switched.operation(), "gradient.sobel.3");
  EXPECT_EQ(switched.results().size(), 4U);
}

TEST(SwitchedGradient, ABuildOrMachineWithoutADeviceRunsOnTheCpuInEveryMode) {
  const cv::Mat img = test_image();
  for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 1;
    SwitchedGradient switched(spec_of(GradientKind::kSobel), policy, no_device());
    lsfm::DerivativeGradient<uchar, short, float, float, lsfm::SobelDerivative> cpu;
    switched.process(img);
    EXPECT_EQ(switched.backend(), Backend::kCpu);
    expect_equals_cpu(switched, cpu, img);
  }
}

TEST(SwitchedGradient, AnImageBelowTheThresholdStaysOnTheCpuInAuto) {
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 1000000;
  SwitchedGradient switched(spec_of(GradientKind::kSobel), policy, usable_device());
  switched.process(test_image());
  EXPECT_EQ(switched.backend(), Backend::kCpu);
}

TEST(SwitchedGradient, LargeKernelStaysOnCpu) {
  // A Gaussian derivative of 33 taps is more than the GPU's separable filters take.
  SwitchedGradient switched(spec_of(GradientKind::kGaussian, 33), policy_of(BackendMode::kCuda), usable_device());
  switched.process(test_image(80, 90));
  EXPECT_EQ(switched.backend(), Backend::kCpu);
  EXPECT_NE(switched.choice().reason.find("33 taps"), std::string::npos) << switched.choice().reason;
}

TEST(SwitchedGradient, ASobelTheBackendsCouldRoundDifferentlyStaysOnTheCpu) {
  for (const int kernel_size : {9, 31}) {
    SwitchedGradient switched(spec_of(GradientKind::kSobel, kernel_size), policy_of(BackendMode::kCuda),
                              usable_device());
    const cv::Mat img = test_image();
    switched.process(img);
    EXPECT_EQ(switched.backend(), Backend::kCpu);
    EXPECT_NE(switched.choice().reason.find("halfway between two whole numbers"), std::string::npos)
        << switched.choice().reason;
    lsfm::DerivativeGradient<uchar, short, float, float, lsfm::SobelDerivative> cpu(
        {{"grad_kernel_size", kernel_size}});
    expect_equals_cpu(switched, cpu, img);
  }
}

TEST(SwitchedGradient, AResponseThatIsNotExactInFloatStaysOnTheCpu) {
  GradientSpec spec = spec_of(GradientKind::kGaussian, 31);
  spec.scale = 3000.0;
  SwitchedGradient switched(spec, policy_of(BackendMode::kCuda), usable_device());
  switched.process(test_image());
  EXPECT_EQ(switched.backend(), Backend::kCpu);
  EXPECT_NE(switched.choice().reason.find("the derivative's response"), std::string::npos) << switched.choice().reason;
}

TEST(SwitchedGradient, TheKernelsOfTheCalibrationAreNoReasonForTheCpu) {
  for (const GradientSpec& spec : {spec_of(GradientKind::kSobel, 5), spec_of(GradientKind::kSobel, 7),
                                   spec_of(GradientKind::kScharr), spec_of(GradientKind::kGaussian, 31)}) {
    SwitchedGradient switched(spec, policy_of(BackendMode::kCuda), usable_device());
    switched.process(test_image());
    EXPECT_EQ(switched.choice().reason.find("the derivative's"), std::string::npos) << switched.choice().reason;
  }
}

TEST(SwitchedGradient, AnImageNotLargerThanTheKernelReachStaysOnTheCpu) {
  // The GPU filters reflect a border once and the CPU's periodically, so a narrow image would differ.
  SwitchedGradient switched(spec_of(GradientKind::kGaussian, 15), policy_of(BackendMode::kCuda), usable_device());
  switched.process(test_image(40, 7));
  EXPECT_EQ(switched.backend(), Backend::kCpu);
  EXPECT_NE(switched.choice().reason.find("reach of 7"), std::string::npos) << switched.choice().reason;
}

TEST(SwitchedGradient, ARegionOfALargerImageStaysOnTheCpu) {
  // The CPU reads the pixels around a region from its parent, which an upload would drop.
  const cv::Mat parent = test_image(120, 140);
  const cv::Mat region = parent(cv::Rect(20, 20, 60, 50));
  SwitchedGradient switched(spec_of(GradientKind::kSobel), policy_of(BackendMode::kCuda), usable_device());
  switched.process(region);
  EXPECT_EQ(switched.backend(), Backend::kCpu);
  EXPECT_NE(switched.choice().reason.find("region"), std::string::npos) << switched.choice().reason;

  lsfm::DerivativeGradient<uchar, short, float, float, lsfm::SobelDerivative> cpu;
  expect_equals_cpu(switched, cpu, region);
}

TEST(SwitchedGradient, ARejectedImageThrows) {
  SwitchedGradient switched(spec_of(GradientKind::kSobel), policy_of(BackendMode::kCpu), no_device());
  EXPECT_THROW(switched.process(cv::Mat()), std::invalid_argument);
  EXPECT_THROW(switched.process(cv::Mat(8, 8, CV_32FC1)), std::invalid_argument);
  EXPECT_THROW(switched.process(cv::Mat(8, 8, CV_8UC3)), std::invalid_argument);
}

TEST(SwitchedGradient, TheLastImageDecidesTheBackendAndTheResults) {
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 1;
  SwitchedGradient switched(spec_of(GradientKind::kSobel), policy, no_device());
  const cv::Mat a = test_image(40, 50);
  const cv::Mat b = test_image(30, 70);
  switched.process(a);
  EXPECT_EQ(switched.gx().size(), a.size());
  switched.process(b);
  EXPECT_EQ(switched.gx().size(), b.size());
  EXPECT_EQ(switched.magnitude().size(), b.size());
}

#if defined(LSFM_WITH_CUDA)

/// @brief True when a device is usable; the device cases run only there.
bool have_device() { return lsfm::cuda_available(0); }

/// @brief True when the job requires a device: a missing one then fails the test instead of skipping it
bool device_required() { return !lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty(); }

TEST(SwitchedGradient, DeviceMatchesCpu) {
  if (!have_device()) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  cv::Mat img = test_image(200, 311);
  // A vertical step of 0 to 255 gives the largest derivative; that of the Gaussian leaves the range of `short`.
  img.colRange(0, 100).setTo(0);
  img.colRange(100, 200).setTo(255);
  for (const GradientSpec& spec :
       {spec_of(GradientKind::kSobel, 3), spec_of(GradientKind::kSobel, 7), spec_of(GradientKind::kScharr),
        spec_of(GradientKind::kGaussian, 7), spec_of(GradientKind::kGaussian, 31)}) {
    SwitchedGradient device(spec, policy_of(BackendMode::kCuda));
    SwitchedGradient host(spec, policy_of(BackendMode::kCpu));
    device.process(img);
    host.process(img);
    ASSERT_EQ(device.backend(), Backend::kCuda) << lsfm::gradient_operation(spec);
    ASSERT_EQ(host.backend(), Backend::kCpu);

    EXPECT_EQ(count_different(device.gx(), host.gx()), 0) << lsfm::gradient_operation(spec);
    EXPECT_EQ(count_different(device.gy(), host.gy()), 0) << lsfm::gradient_operation(spec);

    const cv::Mat dm = device.magnitude();
    const cv::Mat hm = host.magnitude();
    cv::Mat diff;
    cv::absdiff(dm, hm, diff);
    cv::Mat bound = cv::max(hm, 1.0F) * 1e-5;
    EXPECT_EQ(cv::countNonZero(diff > bound), 0) << lsfm::gradient_operation(spec);

    // The direction agrees modulo a full turn, which also covers an angle at the wrap between pi and -pi.
    const cv::Mat dd = device.direction();
    const cv::Mat hd = host.direction();
    cv::Mat delta;
    cv::absdiff(dd, hd, delta);
    cv::Mat wrapped = cv::abs(delta - static_cast<float>(2.0 * CV_PI));
    cv::Mat best = cv::min(delta, wrapped);
    EXPECT_EQ(cv::countNonZero(best > 1e-4), 0) << lsfm::gradient_operation(spec);
  }
}

#endif

}  // namespace
