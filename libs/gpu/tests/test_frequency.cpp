/// @file test_frequency.cpp
/// @brief Tests of the frequency-domain operators that follow the backend policy

#include <gpu/detail/frequency_bank.hpp>
#include <gpu/frequency.hpp>
#include <imgproc/pc_lgf.hpp>
#include <imgproc/pc_sqf.hpp>
#include <imgproc/quadratureLGF.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::PhaseCongruencyKind;
using lsfm::PhaseCongruencySpec;
using lsfm::QuadratureLgfSpec;
using lsfm::SwitchedPhaseCongruency;
using lsfm::SwitchedQuadratureLgf;
using CpuQuadrature = lsfm::QuadratureLGF<uchar, float>;
using CpuLgf = lsfm::PCLgf<uchar, float>;
using CpuSqf = lsfm::PCSqf<uchar, float>;
using Filter = lsfm::QuadratureI<uchar, float, float, float, float>;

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
void expect_equals_cpu(const Filter& switched, Filter& cpu, const cv::Mat& img) {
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

/// @brief An image with lines, a box and a disc on a slightly noisy ground, so that phase congruency has features.
cv::Mat scene(int rows, int cols, int shift = 0) {
  cv::Mat img(rows, cols, CV_8UC1);
  cv::RNG rng(11 + static_cast<unsigned>(shift));
  rng.fill(img, cv::RNG::UNIFORM, 58, 63);
  cv::rectangle(img, cv::Rect(cols / 8 + shift, rows / 8, cols / 3, rows / 2), cv::Scalar(190), cv::FILLED);
  cv::circle(img, cv::Point(2 * cols / 3, rows / 2 + shift), rows / 5, cv::Scalar(230), cv::FILLED);
  cv::line(img, cv::Point(shift, rows - 3), cv::Point(cols - 1, rows / 3), cv::Scalar(10), 2);
  return img;
}

PhaseCongruencySpec pc_spec(PhaseCongruencyKind kind, double noise_method = -1) {
  PhaseCongruencySpec spec;
  spec.kind = kind;
  spec.noise_method = noise_method;
  return spec;
}

constexpr PhaseCongruencyKind kKinds[] = {PhaseCongruencyKind::kLgf, PhaseCongruencyKind::kSqf};

/// @brief The CPU operator a spec stands for, as the filter it is and as the phase congruency it computes.
struct CpuReference {
  std::unique_ptr<Filter> filter{};
  const lsfm::PhaseCongruencyI<float>* congruency = nullptr;
};

template <class Operator>
CpuReference reference_of(std::unique_ptr<Operator> cpu) {
  CpuReference reference;
  reference.congruency = cpu.get();
  reference.filter = std::move(cpu);
  return reference;
}

CpuReference make_reference(const PhaseCongruencySpec& spec) {
  if (spec.kind == PhaseCongruencyKind::kLgf) {
    return reference_of(std::make_unique<CpuLgf>(spec.scales, spec.min_wavelength, spec.wavelength_factor,
                                                 spec.sigma_on_f, spec.k, spec.cut_off, spec.gain, spec.deviation_gain,
                                                 spec.noise_method));
  }
  return reference_of(std::make_unique<CpuSqf>(spec.scale, spec.scale_factor, spec.kernel_spacing, spec.scales, spec.k,
                                               spec.cut_off, spec.gain, spec.deviation_gain, spec.noise_method));
}

/// @brief Expect every result of the switched operator to equal the CPU class's on an image, bit for bit.
void expect_pc_equals_cpu(const SwitchedPhaseCongruency& switched, CpuReference& cpu, const cv::Mat& img) {
  expect_equals_cpu(switched, *cpu.filter, img);
  EXPECT_TRUE(cv::checkRange(cpu.congruency->phaseCongruency()));
  EXPECT_EQ(count_different(switched.phaseCongruency(), cpu.congruency->phaseCongruency()), 0);
}

/// @brief Expect a response within 1e-3 of the largest absolute value of the CPU's.
void expect_close(const cv::Mat& actual, const cv::Mat& expected, const std::string& what) {
  ASSERT_EQ(actual.size(), expected.size()) << what;
  ASSERT_EQ(actual.type(), expected.type()) << what;
  // A norm ignores NaN, so a result that is not finite would pass the comparison below.
  EXPECT_TRUE(cv::checkRange(actual)) << what << " is not finite";
  EXPECT_TRUE(cv::checkRange(expected)) << what << " of the CPU operator is not finite";
  const double bound = 1e-3 * cv::norm(expected, cv::NORM_INF);
  EXPECT_GT(bound, 0.0) << what;
  const double difference = cv::norm(actual, expected, cv::NORM_INF);
  EXPECT_LE(difference, bound) << what << ": the largest difference is " << difference << ", the bound " << bound;
}

/// @brief The spectrum of an image as the device computes it: replicated padding and a complex transform.
cv::Mat spectrum_of(const lsfm::detail::FrequencyBank& bank, const cv::Mat& img) {
  cv::Mat src;
  img.convertTo(src, CV_32F);
  cv::copyMakeBorder(src, src, 0, bank.dft.height - img.rows, 0, bank.dft.width - img.cols, cv::BORDER_REPLICATE);
  cv::Mat spectrum;
  cv::dft(src, spectrum, cv::DFT_COMPLEX_OUTPUT);
  return spectrum;
}

/// @brief The responses of one scale of a bank: a product with each filter, the inverse transform and a crop.
void apply_scale(const lsfm::detail::FrequencyBank& bank,
                 std::size_t index,
                 const cv::Mat& spectrum,
                 cv::Mat& even,
                 cv::Mat& ox,
                 cv::Mat& oy) {
  const auto& scale = bank.scales.at(index);
  cv::Mat even_filter, product, response;
  cv::merge(std::vector<cv::Mat>{scale.even, scale.even}, even_filter);
  cv::multiply(spectrum, even_filter, product);
  cv::dft(product, response, cv::DFT_INVERSE | cv::DFT_SCALE);
  const cv::Rect region(cv::Point(0, 0), bank.image);
  cv::extractChannel(response(region), even, 0);

  cv::mulSpectrums(spectrum, scale.odd, product, 0);
  cv::dft(product, response, cv::DFT_INVERSE | cv::DFT_SCALE);
  cv::extractChannel(response(region), ox, bank.swap_odd ? 1 : 0);
  cv::extractChannel(response(region), oy, bank.swap_odd ? 0 : 1);
}

/// @brief The responses summed over the scales and the phase congruency of a bank.
struct Accumulated {
  cv::Mat even{};
  cv::Mat ox{};
  cv::Mat oy{};
  cv::Mat energy{};
  cv::Mat congruency{};
};

/// @brief Apply a phase congruency bank with OpenCV's CPU calls, scale by scale and formula by formula as the device
/// does, so that the filters, the x and y convention and the formula are checked without a device.
Accumulated accumulate(const lsfm::detail::FrequencyBank& bank, const cv::Mat& img) {
  // The caller has checked that the bank has them.
  const auto p = bank.congruency.value_or(lsfm::detail::PhaseCongruencyParameters());
  const int scales = static_cast<int>(bank.scales.size());
  const double eps = lsfm::detail::kPhaseCongruencyEpsilon;
  const cv::Mat spectrum = spectrum_of(bank, img);

  Accumulated sum;
  cv::Mat even, ox, oy, amplitude, sum_amplitude, max_amplitude;
  float threshold = 0;
  for (std::size_t s = 0; s != bank.scales.size(); ++s) {
    apply_scale(bank, s, spectrum, even, ox, oy);
    cv::magnitude(ox, oy, amplitude);
    cv::magnitude(amplitude, even, amplitude);
    if (s == 0) {
      sum.even = even.clone();
      sum.ox = ox.clone();
      sum.oy = oy.clone();
      sum_amplitude = amplitude.clone();
      max_amplitude = amplitude.clone();
      threshold = lsfm::detail::noise_threshold(amplitude, scales, p);
    } else {
      sum.even += even;
      sum.ox += ox;
      sum.oy += oy;
      sum_amplitude += amplitude;
      cv::max(max_amplitude, amplitude, max_amplitude);
    }
  }

  cv::Mat odd, t, sine, weight, above, ratio;
  cv::magnitude(sum.ox, sum.oy, odd);
  cv::magnitude(odd, sum.even, sum.energy);
  cv::divide(sum.energy, sum_amplitude + eps, t);
  cv::min(t, 1.0, t);
  cv::Mat one_minus = 1.0 - t;
  cv::Mat one_plus = t + 1.0;
  cv::sqrt(one_minus.mul(one_plus), sine);
  cv::Mat deviation(img.size(), CV_32F);
  for (int y = 0; y != img.rows; ++y) {
    for (int x = 0; x != img.cols; ++x) {
      deviation.at<float>(y, x) = std::atan2(sine.at<float>(y, x), t.at<float>(y, x));
    }
  }
  deviation.convertTo(deviation, CV_32F, -p.deviation_gain, 1.0);
  cv::max(deviation, 0.0, deviation);
  cv::subtract(sum.energy, cv::Scalar(threshold), above);
  cv::max(above, 0.0, above);
  cv::divide(above, sum.energy + eps, ratio);

  cv::divide(sum_amplitude, max_amplitude + eps, weight);
  weight.convertTo(weight, CV_32F, 1.0 / (scales - 1), -1.0 / (scales - 1));
  weight.convertTo(weight, CV_32F, -p.gain, p.cut_off * p.gain);
  cv::exp(weight, weight);
  weight += 1;
  cv::divide(1.0, weight, weight);
  sum.congruency = weight.mul(deviation.mul(ratio));
  return sum;
}

/// @brief Expect phase congruency within 1e-2 of the CPU's in at least 99 percent of the pixels.
void expect_close_congruency(const cv::Mat& actual, const cv::Mat& expected, const std::string& what) {
  ASSERT_EQ(actual.size(), expected.size()) << what;
  ASSERT_EQ(actual.type(), expected.type()) << what;
  // A comparison with NaN is false, so a result that is not finite would count as close.
  ASSERT_TRUE(cv::checkRange(actual)) << what << " is not finite";
  ASSERT_TRUE(cv::checkRange(expected)) << what << " of the CPU operator is not finite";
  cv::Mat delta;
  cv::absdiff(actual, expected, delta);
  const double share = cv::countNonZero(delta > 1e-2) / static_cast<double>(delta.total());
  const double largest = cv::norm(delta, cv::NORM_INF);
  std::cout << what << ": largest difference " << largest << ", share of pixels off by more than 0.01 " << share
            << "\n";
  EXPECT_LE(share, 0.01) << what << ": the largest difference is " << largest;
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
      apply_scale(bank, 0, spectrum_of(bank, img), even, ox, oy);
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

TEST(SwitchedPhaseCongruency, PhaseCongruencyCpuPath) {
  // 64 x 80 is already a DFT size, 61 x 83 is padded to 64 x 90, 45 x 75 has two odd sides, and 128 x 128 is the size
  // of the CPU classes' own probe image.
  for (const cv::Mat& img : {scene(128, 128), scene(64, 80), scene(61, 83), scene(45, 75)}) {
    for (const auto kind : kKinds) {
      for (const double noise_method : {-1.0, -2.0, 5.0}) {
        SCOPED_TRACE(lsfm::to_string(kind) + " noise " + std::to_string(noise_method));
        const PhaseCongruencySpec spec = pc_spec(kind, noise_method);
        SwitchedPhaseCongruency switched(spec, policy_of(BackendMode::kCpu), no_device());
        CpuReference cpu = make_reference(spec);
        switched.process(img);
        EXPECT_EQ(switched.backend(), Backend::kCpu);
        EXPECT_FALSE(switched.choice().reason.empty());
        expect_pc_equals_cpu(switched, cpu, img);
        EXPECT_GT(cv::countNonZero(switched.phaseCongruency() > 0.1), 0);
      }
    }
  }
}

TEST(SwitchedPhaseCongruency, ImagesOfChangingSizeAndRegionsFollowTheCpuOperator) {
  const cv::Mat parent = scene(120, 140);
  for (const auto kind : kKinds) {
    SwitchedPhaseCongruency switched(pc_spec(kind), policy_of(BackendMode::kCpu), no_device());
    CpuReference cpu = make_reference(pc_spec(kind));
    for (const cv::Mat& img : {scene(40, 50), scene(40, 50, 3), scene(61, 83), scene(40, 50)}) {
      switched.process(img);
      expect_pc_equals_cpu(switched, cpu, img);
    }
    switched.process(parent(cv::Rect(20, 30, 83, 61)));
    expect_pc_equals_cpu(switched, cpu, parent(cv::Rect(20, 30, 83, 61)).clone());
  }
}

TEST(SwitchedPhaseCongruency, KindsHaveNames) {
  EXPECT_EQ(lsfm::to_string(PhaseCongruencyKind::kLgf), "pc_lgf");
  EXPECT_EQ(lsfm::to_string(PhaseCongruencyKind::kSqf), "pc_sqf");
  EXPECT_EQ(lsfm::parse_phase_congruency_kind("pc_lgf"), PhaseCongruencyKind::kLgf);
  EXPECT_EQ(lsfm::parse_phase_congruency_kind("PC_SQF"), PhaseCongruencyKind::kSqf);
  EXPECT_THROW(static_cast<void>(lsfm::parse_phase_congruency_kind("lgf")), std::invalid_argument);
  EXPECT_THROW(static_cast<void>(lsfm::parse_phase_congruency_kind("")), std::invalid_argument);
}

TEST(SwitchedPhaseCongruency, RangesAndNamesFollowTheCpuOperator) {
  for (const auto kind : kKinds) {
    SwitchedPhaseCongruency switched(pc_spec(kind), policy_of(BackendMode::kCpu), no_device());
    const CpuReference cpu = make_reference(pc_spec(kind));
    EXPECT_EQ(switched.evenRange().lower, cpu.filter->evenRange().lower);
    EXPECT_EQ(switched.evenRange().upper, cpu.filter->evenRange().upper);
    EXPECT_EQ(switched.oddRange().upper, cpu.filter->oddRange().upper);
    EXPECT_EQ(switched.energyRange().upper, cpu.filter->energyRange().upper);
    EXPECT_EQ(switched.directionRange().upper, cpu.filter->directionRange().upper);
    EXPECT_EQ(switched.phaseRange().lower, cpu.filter->phaseRange().lower);
    EXPECT_EQ(switched.energyThreshold(0.5), cpu.filter->energyThreshold(0.5));
    EXPECT_EQ(switched.phaseCongruencyRange().upper, cpu.congruency->phaseCongruencyRange().upper);
    EXPECT_EQ(switched.intensityRange().upper, 255);
    EXPECT_EQ(switched.name(), "switched_" + lsfm::to_string(kind));
    EXPECT_EQ(switched.operation(), "frequency." + lsfm::to_string(kind) + ".4");
    EXPECT_EQ(switched.spec().kind, kind);
    EXPECT_EQ(switched.backend(), Backend::kCpu);
    switched.process(scene(40, 50));
    EXPECT_EQ(switched.results().size(), 8U);
  }
  PhaseCongruencySpec six = pc_spec(PhaseCongruencyKind::kSqf);
  six.scales = 6;
  const SwitchedPhaseCongruency switched(six, policy_of(BackendMode::kCpu), no_device());
  EXPECT_EQ(switched.operation(), "frequency.pc_sqf.6");
  const PhaseCongruencySpec defaults;
  EXPECT_EQ(defaults.scales, 4);
  EXPECT_EQ(defaults.min_wavelength, 3.0F);
  EXPECT_EQ(defaults.wavelength_factor, 2.1F);
  EXPECT_EQ(defaults.sigma_on_f, 0.55F);
  EXPECT_EQ(defaults.scale, 1.0F);
  EXPECT_EQ(defaults.scale_factor, 2.0F);
  EXPECT_EQ(defaults.kernel_spacing, 1.0F);
}

TEST(SwitchedPhaseCongruency, ABankOfOneScaleStaysOnTheCpu) {
  for (const auto kind : kKinds) {
    for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
      PhaseCongruencySpec spec = pc_spec(kind);
      spec.scales = 1;
      BackendPolicy policy = policy_of(mode);
      policy.min_pixels = 1;
      SwitchedPhaseCongruency switched(spec, policy, usable_device());
      CpuReference cpu = make_reference(spec);
      const cv::Mat img = scene(40, 50);
      switched.process(img);
      EXPECT_EQ(switched.backend(), Backend::kCpu);
      EXPECT_NE(switched.choice().reason.find("1 scale"), std::string::npos) << switched.choice().reason;
      expect_pc_equals_cpu(switched, cpu, img);
    }
  }
}

TEST(SwitchedPhaseCongruency, ABuildOrMachineWithoutADeviceRunsOnTheCpuInEveryMode) {
  const cv::Mat img = scene(61, 83);
  for (const auto kind : kKinds) {
    CpuReference cpu = make_reference(pc_spec(kind));
    for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
      BackendPolicy policy = policy_of(mode);
      policy.min_pixels = 1;
      SwitchedPhaseCongruency switched(pc_spec(kind), policy, no_device());
      switched.process(img);
      EXPECT_EQ(switched.backend(), Backend::kCpu);
      expect_pc_equals_cpu(switched, cpu, img);
    }
  }
}

TEST(SwitchedPhaseCongruency, ABadImageIsRefused) {
  SwitchedPhaseCongruency switched(PhaseCongruencySpec(), policy_of(BackendMode::kCpu), no_device());
  EXPECT_THROW(switched.process(cv::Mat()), std::invalid_argument);
  EXPECT_THROW(switched.process(cv::Mat(8, 8, CV_32FC1)), std::invalid_argument);
  EXPECT_THROW(switched.process(cv::Mat(8, 8, CV_8UC3)), std::invalid_argument);
}

TEST(SwitchedPhaseCongruency, ABadSpecIsRefused) {
  const auto refused = [](const PhaseCongruencySpec& spec) {
    EXPECT_THROW(SwitchedPhaseCongruency(spec, policy_of(BackendMode::kCpu), no_device()), std::invalid_argument);
  };
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  using Field = float PhaseCongruencySpec::*;
  const std::vector<Field> shared{&PhaseCongruencySpec::k, &PhaseCongruencySpec::cut_off, &PhaseCongruencySpec::gain,
                                  &PhaseCongruencySpec::deviation_gain};
  const std::vector<Field> lgf_fields{&PhaseCongruencySpec::min_wavelength, &PhaseCongruencySpec::wavelength_factor,
                                      &PhaseCongruencySpec::sigma_on_f};
  const std::vector<Field> sqf_fields{&PhaseCongruencySpec::scale, &PhaseCongruencySpec::scale_factor,
                                      &PhaseCongruencySpec::kernel_spacing};
  for (const auto kind : kKinds) {
    const bool lgf = kind == PhaseCongruencyKind::kLgf;
    std::vector<Field> fields = shared;
    const std::vector<Field>& own = lgf ? lgf_fields : sqf_fields;
    fields.insert(fields.end(), own.begin(), own.end());
    for (const Field field : fields) {
      for (const float bad : {0.0F, -1.0F, nan, inf}) {
        PhaseCongruencySpec spec = pc_spec(kind);
        spec.*field = bad;
        refused(spec);
      }
    }
    // A factor of 1 between the scales divides the noise estimate by zero, a bandwidth of 1 the Log-Gabor filter.
    PhaseCongruencySpec spec = pc_spec(kind);
    (lgf ? spec.wavelength_factor : spec.scale_factor) = 1.0F;
    refused(spec);
    if (lgf) {
      spec = pc_spec(kind);
      spec.sigma_on_f = 1.0F;
      refused(spec);
    }
    spec = pc_spec(kind);
    spec.scales = 0;
    refused(spec);
    spec.scales = 17;
    refused(spec);
    refused(pc_spec(kind, std::numeric_limits<double>::quiet_NaN()));
    refused(pc_spec(kind, std::numeric_limits<double>::infinity()));
    // Negative values other than -1 and -2 mean nothing.
    for (const double method : {-3.0, -2.5, -1.5, -0.5}) refused(pc_spec(kind, method));
    EXPECT_NO_THROW(SwitchedPhaseCongruency(pc_spec(kind, 0.0), policy_of(BackendMode::kCpu), no_device()));
  }
}

TEST(SwitchedPhaseCongruency, TheFilterBankReproducesTheCpuResults) {
  // 64 x 80 is already a DFT size, 61 x 83 is padded to 64 x 90, 45 x 80 has one odd side and 45 x 75 two.
  for (const cv::Mat& img : {scene(64, 80), scene(61, 83), scene(45, 80), scene(45, 75)}) {
    for (const auto kind : kKinds) {
      for (const double noise_method : {-1.0, -2.0, 0.0, 5.0}) {
        const PhaseCongruencySpec spec = pc_spec(kind, noise_method);
        const std::string what = lsfm::to_string(kind) + " noise " + std::to_string(noise_method) + " of " +
                                 std::to_string(img.cols) + "x" + std::to_string(img.rows);
        SCOPED_TRACE(what);
        const lsfm::detail::FrequencyBank bank = lsfm::detail::make_phase_congruency_bank(img.size(), spec);
        EXPECT_EQ(bank.image, img.size());
        EXPECT_EQ(bank.dft, cv::Size(cv::getOptimalDFTSize(img.cols), cv::getOptimalDFTSize(img.rows)));
        EXPECT_EQ(bank.swap_odd, kind == PhaseCongruencyKind::kSqf);
        ASSERT_TRUE(bank.congruency.has_value());
        ASSERT_EQ(bank.scales.size(), 4U);
        for (const auto& scale : bank.scales) {
          ASSERT_EQ(scale.even.type(), CV_32FC1);
          ASSERT_EQ(scale.odd.type(), CV_32FC2);
          ASSERT_EQ(scale.even.size(), bank.dft);
          ASSERT_EQ(scale.odd.size(), bank.dft);
        }

        CpuReference cpu = make_reference(spec);
        cpu.filter->process(img);
        cv::Mat cox, coy;
        cpu.filter->odd(cox, coy);
        const Accumulated sum = accumulate(bank, img);
        expect_close(sum.even, cpu.filter->even(), "even");
        expect_close(sum.ox, cox, "odd x");
        expect_close(sum.oy, coy, "odd y");
        expect_close(sum.energy, cpu.filter->energy(), "energy");
        expect_close_congruency(sum.congruency, cpu.congruency->phaseCongruency(), what);
        EXPECT_GT(cv::countNonZero(sum.congruency > 0.1), 0);
      }
    }
  }
}

TEST(SwitchedPhaseCongruency, ABlackImageHasNoPhaseCongruency) {
  const cv::Mat black(48, 64, CV_8UC1, cv::Scalar(0));
  for (const auto kind : kKinds) {
    for (const double noise_method : {-1.0, -2.0}) {
      SCOPED_TRACE(lsfm::to_string(kind) + " noise " + std::to_string(noise_method));
      const PhaseCongruencySpec spec = pc_spec(kind, noise_method);
      SwitchedPhaseCongruency switched(spec, policy_of(BackendMode::kCpu), no_device());
      switched.process(black);
      EXPECT_EQ(cv::countNonZero(switched.phaseCongruency() != 0), 0);

      const lsfm::detail::FrequencyBank bank = lsfm::detail::make_phase_congruency_bank(black.size(), spec);
      EXPECT_EQ(cv::countNonZero(accumulate(bank, black).congruency != 0), 0);
    }
  }
}

TEST(SwitchedPhaseCongruency, ADeviceFailureFallsBackToTheCpu) {
  // The context claims a usable device, and no machine has a device of this index.
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;
  for (const auto kind : kKinds) {
    SwitchedPhaseCongruency switched(pc_spec(kind), policy, usable_device());
    CpuReference cpu = make_reference(pc_spec(kind));
    for (const cv::Mat& img : {scene(61, 83), scene(40, 50)}) {
      switched.process(img);
      EXPECT_EQ(switched.backend(), Backend::kCpu);
#if defined(LSFM_WITH_CUDA)
      EXPECT_NE(switched.choice().reason.find("the device failed"), std::string::npos) << switched.choice().reason;
#else
      EXPECT_NE(switched.choice().reason.find("no CUDA"), std::string::npos) << switched.choice().reason;
#endif
      expect_pc_equals_cpu(switched, cpu, img);
    }
  }
}

#if defined(LSFM_WITH_CUDA)

/// @brief True when the job requires a device: a missing one then fails a device case instead of skipping it.
bool device_required() { return !lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty(); }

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

/// @brief Expect every filter result of the device path to agree with the CPU class, both having processed an image.
void expect_device_matches_cpu(const Filter& device, const Filter& cpu, const cv::Mat& img) {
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
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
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
      cpu.process(img.clone());
      expect_device_matches_cpu(device, cpu, img);
    }
  }
}

TEST(SwitchedQuadratureLgf, ADeviceResultIsNotChangedByTheNextImage) {
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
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

TEST(SwitchedPhaseCongruency, PhaseCongruencyDeviceMatchesCpu) {
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  const cv::Mat parent = scene(300, 400);
  // 240 x 320 is already a DFT size, 241 x 331 is padded to 243 x 360 and 243 x 375 has two odd sides. Two different
  // images of one size follow each other, as in a video, then the size changes and comes back, and one image is a
  // region of a larger one.
  cv::Mat mirrored;
  cv::flip(scene(240, 320), mirrored, -1);
  const std::vector<cv::Mat> images{
      scene(240, 320), mirrored, scene(241, 331), scene(240, 320), parent(cv::Rect(37, 41, 311, 200)), scene(243, 375)};
  for (const auto kind : kKinds) {
    // With -2 the bound also needs the same fullest histogram bin on both backends. A failure for -2 alone can mean
    // that two bins of one of these images are almost equally full, and not that the device computes something else.
    for (const double noise_method : {-1.0, -2.0, 5.0}) {
      const PhaseCongruencySpec spec = pc_spec(kind, noise_method);
      SwitchedPhaseCongruency device(spec, policy_of(BackendMode::kCuda));
      CpuReference cpu = make_reference(spec);
      for (const cv::Mat& img : images) {
        const std::string what = lsfm::to_string(kind) + " noise " + std::to_string(noise_method) + " of " +
                                 std::to_string(img.cols) + "x" + std::to_string(img.rows);
        SCOPED_TRACE(what);
        cpu.filter->process(img.clone());
        device.process(img);
        ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
        expect_device_matches_cpu(device, *cpu.filter, img);
        expect_close_congruency(device.phaseCongruency(), cpu.congruency->phaseCongruency(), what);
      }
    }
  }
}

TEST(SwitchedPhaseCongruency, ABlackImageHasNoPhaseCongruencyOnADevice) {
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  for (const auto kind : kKinds) {
    for (const double noise_method : {-1.0, -2.0}) {
      SCOPED_TRACE(lsfm::to_string(kind) + " noise " + std::to_string(noise_method));
      SwitchedPhaseCongruency device(pc_spec(kind, noise_method), policy_of(BackendMode::kCuda));
      device.process(cv::Mat(240, 320, CV_8UC1, cv::Scalar(0)));
      ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
      EXPECT_EQ(cv::countNonZero(device.phaseCongruency() != 0), 0);
    }
  }
}

TEST(SwitchedPhaseCongruency, ADeviceResultIsNotChangedByTheNextImage) {
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  for (const auto kind : kKinds) {
    SwitchedPhaseCongruency device(pc_spec(kind), policy_of(BackendMode::kCuda));
    device.process(scene(240, 320));
    ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
    const cv::Mat even = device.even();
    const cv::Mat congruency = device.phaseCongruency();
    const cv::Mat even_before = even.clone();
    const cv::Mat congruency_before = congruency.clone();
    device.process(scene(240, 320, 17));
    EXPECT_GT(count_different(device.even(), even_before), 0);
    EXPECT_GT(count_different(device.phaseCongruency(), congruency_before), 0);
    EXPECT_EQ(count_different(even, even_before), 0);
    EXPECT_EQ(count_different(congruency, congruency_before), 0);
  }
}

#endif

}  // namespace
