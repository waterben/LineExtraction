/// @file test_frequency.cpp
/// @brief Tests of the frequency-domain operators that follow the backend policy

#include <gpu/detail/frequency_bank.hpp>
#include <gpu/frequency.hpp>
#include <imgproc/quadratureLGF.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <string>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::QuadratureLgfSpec;
using lsfm::SwitchedQuadratureLgf;
using CpuQuadrature = lsfm::QuadratureLGF<uchar, float>;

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

QuadratureLgfSpec spec_of(float wavelength, float sigma_on_f) {
  QuadratureLgfSpec spec;
  spec.wavelength = wavelength;
  spec.sigma_on_f = sigma_on_f;
  return spec;
}

int count_different(const cv::Mat& a, const cv::Mat& b) {
  EXPECT_EQ(a.size(), b.size());
  EXPECT_EQ(a.type(), b.type());
  if (a.size() != b.size() || a.type() != b.type()) return -1;
  return cv::countNonZero(a.reshape(1) != b.reshape(1));
}

/// @brief Expect the switched filter's results to equal the CPU class's on an image, bit for bit.
void expect_equals_cpu(const SwitchedQuadratureLgf& switched, CpuQuadrature& cpu, const cv::Mat& img) {
  cpu.process(img);
  EXPECT_EQ(count_different(switched.even(), cpu.even()), 0);
  cv::Mat sox, soy, cox, coy;
  switched.odd(sox, soy);
  cpu.odd(cox, coy);
  EXPECT_EQ(count_different(sox, cox), 0);
  EXPECT_EQ(count_different(soy, coy), 0);
  EXPECT_EQ(count_different(switched.odd(), cpu.odd()), 0);
  EXPECT_EQ(count_different(switched.direction(), cpu.direction()), 0);
  EXPECT_EQ(count_different(switched.energy(), cpu.energy()), 0);
  EXPECT_EQ(count_different(switched.phase(), cpu.phase()), 0);
}

/// @brief Expect a response within 1e-3 of the largest absolute value of the CPU's.
void expect_close(const cv::Mat& actual, const cv::Mat& expected, const std::string& what) {
  ASSERT_EQ(actual.size(), expected.size()) << what;
  ASSERT_EQ(actual.type(), expected.type()) << what;
  // A norm ignores NaN, so a result that is not finite would pass the comparison below.
  EXPECT_TRUE(cv::checkRange(actual)) << what << " is not finite";
  const double bound = 1e-3 * cv::norm(expected, cv::NORM_INF);
  EXPECT_GT(bound, 0.0) << what;
  const double difference = cv::norm(actual, expected, cv::NORM_INF);
  EXPECT_LE(difference, bound) << what << ": the largest difference is " << difference << ", the bound " << bound;
}

/// @brief The two responses of a filter bank's first scale, computed with OpenCV's CPU DFT as the device computes
/// them: replicated padding, a complex transform, a product with each filter, the inverse and a crop.
void apply_bank(const lsfm::detail::FrequencyBank& bank, const cv::Mat& img, cv::Mat& even, cv::Mat& ox, cv::Mat& oy) {
  cv::Mat src;
  img.convertTo(src, CV_32F);
  cv::copyMakeBorder(src, src, 0, bank.dft.height - img.rows, 0, bank.dft.width - img.cols, cv::BORDER_REPLICATE);
  cv::Mat spectrum;
  cv::dft(src, spectrum, cv::DFT_COMPLEX_OUTPUT);

  const auto& scale = bank.scales.front();
  cv::Mat even_filter, product, response;
  cv::merge(std::vector<cv::Mat>{scale.even, scale.even}, even_filter);
  cv::multiply(spectrum, even_filter, product);
  cv::dft(product, response, cv::DFT_INVERSE | cv::DFT_SCALE);
  const cv::Rect region(cv::Point(0, 0), img.size());
  cv::extractChannel(response(region), even, 0);

  cv::mulSpectrums(spectrum, scale.odd, product, 0);
  cv::dft(product, response, cv::DFT_INVERSE | cv::DFT_SCALE);
  cv::extractChannel(response(region), ox, bank.swap_odd ? 1 : 0);
  cv::extractChannel(response(region), oy, bank.swap_odd ? 0 : 1);
}

TEST(SwitchedQuadratureLgf, QuadratureCpuPath) {
  // 64 x 80 is already a DFT size; 61 x 83 is padded to 64 x 90.
  for (const cv::Mat& img : {test_image(64, 80), test_image(61, 83)}) {
    for (const QuadratureLgfSpec& spec : {QuadratureLgfSpec(), spec_of(8.0F, 0.7F)}) {
      SwitchedQuadratureLgf switched(spec, policy_of(BackendMode::kCpu), no_device());
      CpuQuadrature cpu(spec.wavelength, spec.sigma_on_f);
      switched.process(img);
      EXPECT_EQ(switched.backend(), Backend::kCpu);
      EXPECT_FALSE(switched.choice().reason.empty());
      expect_equals_cpu(switched, cpu, img);
    }
  }
}

TEST(SwitchedQuadratureLgf, RangesAndNamesFollowTheCpuOperator) {
  SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy_of(BackendMode::kCpu), no_device());
  const CpuQuadrature cpu;
  EXPECT_EQ(switched.evenRange().lower, cpu.evenRange().lower);
  EXPECT_EQ(switched.evenRange().upper, cpu.evenRange().upper);
  EXPECT_EQ(switched.oddRange().upper, cpu.oddRange().upper);
  EXPECT_EQ(switched.energyRange().upper, cpu.energyRange().upper);
  EXPECT_EQ(switched.directionRange().upper, cpu.directionRange().upper);
  EXPECT_EQ(switched.phaseRange().lower, cpu.phaseRange().lower);
  EXPECT_EQ(switched.energyThreshold(0.5), cpu.energyThreshold(0.5));
  EXPECT_EQ(switched.intensityRange().upper, 255);
  EXPECT_EQ(switched.name(), "switched_quadrature_lgf");
  EXPECT_EQ(switched.operation(), "frequency.quadrature_lgf.1");
  EXPECT_EQ(switched.spec().wavelength, 5.0F);
  EXPECT_EQ(switched.spec().sigma_on_f, 0.55F);
  EXPECT_EQ(switched.backend(), Backend::kCpu);
  switched.process(test_image());
  EXPECT_EQ(switched.results().size(), 7U);
}

TEST(SwitchedQuadratureLgf, ABuildOrMachineWithoutADeviceRunsOnTheCpuInEveryMode) {
  const cv::Mat img = test_image();
  CpuQuadrature cpu;
  for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 1;
    SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy, no_device());
    switched.process(img);
    EXPECT_EQ(switched.backend(), Backend::kCpu);
    expect_equals_cpu(switched, cpu, img);
  }
}

TEST(SwitchedQuadratureLgf, AnImageBelowTheThresholdStaysOnTheCpuInAuto) {
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 1000000;
  SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy, usable_device());
  switched.process(test_image());
  EXPECT_EQ(switched.backend(), Backend::kCpu);
}

TEST(SwitchedQuadratureLgf, ImagesOfChangingSizeFollowTheCpuOperator) {
  SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy_of(BackendMode::kCpu), no_device());
  CpuQuadrature cpu;
  for (const cv::Mat& img : {test_image(40, 50), test_image(61, 83), test_image(30, 70), test_image(40, 50)}) {
    switched.process(img);
    EXPECT_EQ(switched.even().size(), img.size());
    expect_equals_cpu(switched, cpu, img);
  }
}

TEST(SwitchedQuadratureLgf, ARegionOfALargerImageGivesTheResultsOfTheRegion) {
  const cv::Mat parent = test_image(120, 140);
  const cv::Mat region = parent(cv::Rect(20, 30, 83, 61));
  SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy_of(BackendMode::kCpu), no_device());
  CpuQuadrature cpu;
  switched.process(region);
  expect_equals_cpu(switched, cpu, region.clone());
}

TEST(SwitchedQuadratureLgf, ABadImageIsRefused) {
  SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy_of(BackendMode::kCpu), no_device());
  EXPECT_THROW(switched.process(cv::Mat()), std::invalid_argument);
  EXPECT_THROW(switched.process(cv::Mat(8, 8, CV_32FC1)), std::invalid_argument);
  EXPECT_THROW(switched.process(cv::Mat(8, 8, CV_8UC3)), std::invalid_argument);
}

TEST(SwitchedQuadratureLgf, ABadSpecIsRefused) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  // At a bandwidth of 1 the logarithm the filter divides by is zero.
  EXPECT_THROW(SwitchedQuadratureLgf(spec_of(5.0F, 1.0F), policy_of(BackendMode::kCpu), no_device()),
               std::invalid_argument);
  for (const float bad : {0.0F, -1.0F, nan, inf}) {
    EXPECT_THROW(SwitchedQuadratureLgf(spec_of(bad, 0.55F), policy_of(BackendMode::kCpu), no_device()),
                 std::invalid_argument)
        << "wavelength " << bad;
    EXPECT_THROW(SwitchedQuadratureLgf(spec_of(5.0F, bad), policy_of(BackendMode::kCpu), no_device()),
                 std::invalid_argument)
        << "sigma_on_f " << bad;
  }
}

TEST(SwitchedQuadratureLgf, TheFilterBankReproducesTheCpuResponses) {
  // 64 x 80 is already a DFT size, 61 x 83 is padded to 64 x 90 and 45 x 75 has two odd sides.
  for (const cv::Mat& img : {test_image(64, 80), test_image(61, 83), test_image(45, 75)}) {
    for (const QuadratureLgfSpec& spec : {QuadratureLgfSpec(), spec_of(8.0F, 0.7F)}) {
      const lsfm::detail::FrequencyBank bank = lsfm::detail::make_quadrature_lgf_bank(img.size(), spec);
      EXPECT_EQ(bank.image, img.size());
      EXPECT_EQ(bank.dft, cv::Size(cv::getOptimalDFTSize(img.cols), cv::getOptimalDFTSize(img.rows)));
      ASSERT_EQ(bank.scales.size(), 1U);
      ASSERT_EQ(bank.scales.front().even.type(), CV_32FC1);
      ASSERT_EQ(bank.scales.front().odd.type(), CV_32FC2);
      ASSERT_EQ(bank.scales.front().even.size(), bank.dft);
      ASSERT_EQ(bank.scales.front().odd.size(), bank.dft);

      CpuQuadrature cpu(spec.wavelength, spec.sigma_on_f);
      cpu.process(img);
      cv::Mat cox, coy, even, ox, oy;
      cpu.odd(cox, coy);
      apply_bank(bank, img, even, ox, oy);
      expect_close(even, cpu.even(), "even");
      expect_close(ox, cox, "odd x");
      expect_close(oy, coy, "odd y");
    }
  }
}

TEST(SwitchedQuadratureLgf, ADeviceFailureFallsBackToTheCpu) {
  // The context claims a usable device, and no machine has a device of this index.
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;
  SwitchedQuadratureLgf switched(QuadratureLgfSpec(), policy, usable_device());
  CpuQuadrature cpu;
  const cv::Mat parent = test_image(120, 140);
  for (const cv::Mat& img : {test_image(61, 83), test_image(40, 50), parent(cv::Rect(20, 30, 83, 61))}) {
    switched.process(img);
    EXPECT_EQ(switched.backend(), Backend::kCpu);
#if defined(LSFM_WITH_CUDA)
    EXPECT_NE(switched.choice().reason.find("the device failed"), std::string::npos) << switched.choice().reason;
#else
    EXPECT_NE(switched.choice().reason.find("no CUDA"), std::string::npos) << switched.choice().reason;
#endif
    expect_equals_cpu(switched, cpu, img.clone());
  }
}

#if defined(LSFM_WITH_CUDA)

/// @brief Expect two angle images to agree within 1e-2 radians modulo a full turn where the mask is set.
void expect_close_angle(const cv::Mat& actual, const cv::Mat& expected, const cv::Mat& mask, const std::string& what) {
  ASSERT_EQ(actual.size(), expected.size()) << what;
  ASSERT_EQ(actual.type(), expected.type()) << what;
  EXPECT_TRUE(cv::checkRange(actual)) << what << " is not finite";
  EXPECT_GT(cv::countNonZero(mask), 0) << what;
  cv::Mat delta;
  cv::absdiff(actual, expected, delta);
  const cv::Mat wrapped = cv::abs(delta - static_cast<float>(2.0 * CV_PI));
  const cv::Mat best = cv::min(delta, wrapped);
  double difference = 0;
  cv::minMaxLoc(best, nullptr, &difference, nullptr, nullptr, mask);
  EXPECT_LE(difference, 1e-2) << what << ": the largest difference is " << difference << " radians";
}

/// @brief Where a magnitude is above a tenth of its largest value.
cv::Mat strong(const cv::Mat& magnitude) {
  double largest = 0;
  cv::minMaxLoc(magnitude, nullptr, &largest);
  return magnitude > 0.1 * largest;
}

/// @brief Expect every result of the device path to agree with the CPU class on an image.
void expect_device_matches_cpu(const SwitchedQuadratureLgf& device, CpuQuadrature& cpu, const cv::Mat& img) {
  cpu.process(img);
  const std::string size = " of " + std::to_string(img.cols) + "x" + std::to_string(img.rows);
  cv::Mat dox, doy, cox, coy;
  device.odd(dox, doy);
  cpu.odd(cox, coy);
  expect_close(device.even(), cpu.even(), "even" + size);
  expect_close(dox, cox, "odd x" + size);
  expect_close(doy, coy, "odd y" + size);
  expect_close(device.energy(), cpu.energy(), "energy" + size);
  expect_close(device.odd(), cpu.odd(), "odd magnitude" + size);

  // An angle is only as good as the length of the vector it belongs to.
  expect_close_angle(device.direction(), cpu.direction(), strong(cpu.odd()), "direction" + size);
  expect_close_angle(device.phase(), cpu.phase(), strong(cpu.energy()), "phase" + size);
}

TEST(SwitchedQuadratureLgf, QuadratureDeviceMatchesCpu) {
  if (!lsfm::cuda_available(0)) GTEST_SKIP() << "no CUDA device";
  const cv::Mat parent = test_image(300, 400);
  // 240 x 320 is already a DFT size, 241 x 331 is padded. Two different images of one size follow each other, as in a
  // video, then the size changes and comes back, and the last image is a region of a larger one.
  cv::Mat mirrored;
  cv::flip(test_image(240, 320), mirrored, -1);
  const std::vector<cv::Mat> images{test_image(240, 320), mirrored, test_image(241, 331), test_image(240, 320),
                                    parent(cv::Rect(37, 41, 311, 200))};
  for (const QuadratureLgfSpec& spec : {QuadratureLgfSpec(), spec_of(8.0F, 0.7F)}) {
    SwitchedQuadratureLgf device(spec, policy_of(BackendMode::kCuda));
    CpuQuadrature cpu(spec.wavelength, spec.sigma_on_f);
    for (const cv::Mat& img : images) {
      device.process(img);
      ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
      expect_device_matches_cpu(device, cpu, img.clone());
    }
  }
}

TEST(SwitchedQuadratureLgf, ADeviceResultIsNotChangedByTheNextImage) {
  if (!lsfm::cuda_available(0)) GTEST_SKIP() << "no CUDA device";
  SwitchedQuadratureLgf device(QuadratureLgfSpec(), policy_of(BackendMode::kCuda));
  device.process(test_image(240, 320));
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  const cv::Mat even = device.even();
  const cv::Mat energy = device.energy();
  const cv::Mat even_before = even.clone();
  const cv::Mat energy_before = energy.clone();
  device.process(cv::Mat(240, 320, CV_8UC1, cv::Scalar(17)));
  EXPECT_GT(count_different(device.even(), even_before), 0);
  EXPECT_GT(count_different(device.energy(), energy_before), 0);
  EXPECT_EQ(count_different(even, even_before), 0);
  EXPECT_EQ(count_different(energy, energy_before), 0);
}

#endif

}  // namespace
