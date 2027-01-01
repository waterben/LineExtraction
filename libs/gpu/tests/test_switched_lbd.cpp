/// @file test_switched_lbd.cpp
/// @brief Tests of the LBD descriptor that follows the backend policy

#include <geometry/line.hpp>
#include <gpu/calibration.hpp>
#include <gpu/environment.hpp>
#include <gpu/lbd.hpp>
#include <lfd/FeatureDescriptorLBD.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::LbdSpec;
using lsfm::LineSegment2f;
using lsfm::SwitchedLbd;
using Lines = std::vector<LineSegment2f>;

constexpr int kWidth = 96;
constexpr int kHeight = 80;
constexpr float kLimit = 16777216.0F;  // 2^24

/// @brief A random gradient image of `CV_16SC1` or `CV_32FC1`.
cv::Mat gradient(int type, std::uint64_t seed, int rows = kHeight, int cols = kWidth) {
  cv::Mat m(rows, cols, type);
  cv::RNG rng(seed);
  rng.fill(m, cv::RNG::UNIFORM, -255.0, 255.0);
  return m;
}

LineSegment2f line(float x1, float y1, float x2, float y2) { return LineSegment2f(lsfm::Vec4f(x1, y1, x2, y2)); }

/// @brief Lines of several lengths and directions, some leaving the image and some shorter than a pixel.
Lines several_lines() {
  return {line(10.0F, 20.0F, 60.0F, 20.0F),      // horizontal
          line(60.0F, 20.0F, 10.0F, 20.0F),      // reversed
          line(30.0F, 5.0F, 30.0F, 70.0F),       // vertical
          line(5.0F, 5.0F, 75.0F, 75.0F),        // diagonal
          line(80.5F, 10.25F, 12.75F, 61.5F),    // sub-pixel ends
          line(-40.0F, -10.0F, 50.0F, 30.0F),    // leaves the image
          line(70.0F, 60.0F, 180.0F, 140.0F),    // leaves the image on the other side
          line(200.0F, 200.0F, 230.0F, 200.0F),  // wholly outside
          line(40.0F, 40.0F, 40.6F, 40.3F),      // shorter than one pixel
          line(20.0F, 30.0F, 21.0F, 30.0F),      // one pixel
          line(25.0F, 25.0F, 25.0F, 25.0F)};     // a point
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

LbdSpec spec_of(int bands, int band_width) {
  LbdSpec spec;
  spec.bands = bands;
  spec.band_width = band_width;
  return spec;
}

SwitchedLbd cpu_lbd(const LbdSpec& spec = LbdSpec()) { return {spec, policy_of(BackendMode::kCpu), no_device()}; }

/// @brief What `FdcLBD` of `lib_lfd` gives for the same input.
template <class MT>
cv::Mat reference(const cv::Mat& dx, const cv::Mat& dy, const Lines& lines, const LbdSpec& spec = LbdSpec()) {
  lsfm::FdcLBD<float, lsfm::LineSegment<float>, MT> creator(dx, dy, static_cast<ushort>(spec.bands),
                                                            static_cast<ushort>(spec.band_width));
  cv::Mat descriptors;
  creator.createMat(lines, descriptors);
  return descriptors;
}

/// @brief Expect the same matrix value by value. With fast-math, as `--config=release` builds, the CPU sums in another
/// order than the device, so the last digits differ.
void expect_same(const cv::Mat& actual, const cv::Mat& expected) {
  ASSERT_EQ(actual.type(), expected.type());
  ASSERT_EQ(actual.rows, expected.rows);
  ASSERT_EQ(actual.cols, expected.cols);
  for (int row = 0; row != actual.rows; ++row) {
    for (int col = 0; col != actual.cols; ++col) {
#if defined(LSFM_FAST_MATH)
      ASSERT_NEAR(actual.at<float>(row, col), expected.at<float>(row, col), 1e-5F)
          << "line " << row << ", value " << col;
#else
      ASSERT_EQ(actual.at<float>(row, col), expected.at<float>(row, col)) << "line " << row << ", value " << col;
#endif
    }
  }
}

TEST(CpuPath, ShortGradientsGiveTheDescriptorsOfFdcLbd) {
  const cv::Mat dx = gradient(CV_16SC1, 1);
  const cv::Mat dy = gradient(CV_16SC1, 2);
  SwitchedLbd lbd = cpu_lbd();
  const cv::Mat& descriptors = lbd.describe(dx, dy, several_lines());
  EXPECT_EQ(&descriptors, &lbd.descriptors());
  EXPECT_EQ(descriptors.cols, 72);
  expect_same(descriptors, reference<short>(dx, dy, several_lines()));
  // The comparison is not one of zeros alone, which only the line shorter than a pixel and the point give.
  EXPECT_TRUE(cv::checkRange(descriptors));
  EXPECT_GT(cv::norm(descriptors.row(0)), 0.0);
  EXPECT_EQ(cv::norm(descriptors.row(8)), 0.0);
}

TEST(CpuPath, FloatGradientsGiveTheDescriptorsOfFdcLbd) {
  const cv::Mat dx = gradient(CV_32FC1, 3);
  const cv::Mat dy = gradient(CV_32FC1, 4);
  SwitchedLbd lbd = cpu_lbd();
  expect_same(lbd.describe(dx, dy, several_lines()), reference<float>(dx, dy, several_lines()));
  EXPECT_GT(cv::norm(lbd.descriptors().row(0)), 0.0);
}

TEST(CpuPath, OtherBandsAndWidthsGiveTheDescriptorsOfFdcLbd) {
  const cv::Mat dx = gradient(CV_16SC1, 5);
  const cv::Mat dy = gradient(CV_16SC1, 6);
  for (const auto& [bands, width] : std::vector<std::pair<int, int>>{{5, 3}, {1, 1}, {1, 100}, {100, 1}}) {
    SCOPED_TRACE(std::to_string(bands) + "x" + std::to_string(width));
    const LbdSpec spec = spec_of(bands, width);
    SwitchedLbd lbd = cpu_lbd(spec);
    const cv::Mat& descriptors = lbd.describe(dx, dy, several_lines());
    EXPECT_EQ(descriptors.cols, bands * 8);
    expect_same(descriptors, reference<short>(dx, dy, several_lines(), spec));
  }
}

TEST(CpuPath, RegionsOfLargerImagesAreDescribed) {
  const cv::Mat parent_dx = gradient(CV_16SC1, 7, 100, 120);
  const cv::Mat parent_dy = gradient(CV_16SC1, 8, 100, 120);
  const cv::Rect region(11, 7, kWidth, kHeight);
  const cv::Mat dx = parent_dx(region);
  const cv::Mat dy = parent_dy(region);
  SwitchedLbd lbd = cpu_lbd();
  expect_same(lbd.describe(dx, dy, several_lines()), reference<short>(dx.clone(), dy.clone(), several_lines()));
}

TEST(CpuPath, AKeptResultDoesNotChange) {
  const cv::Mat dx = gradient(CV_16SC1, 9);
  const cv::Mat dy = gradient(CV_16SC1, 10);
  SwitchedLbd lbd = cpu_lbd();
  const cv::Mat kept = lbd.describe(dx, dy, several_lines());
  const cv::Mat copy = kept.clone();
  // Another input of the same number of lines, so the result has the same size.
  lbd.describe(dy, dx, several_lines());
  expect_same(kept, copy);
  EXPECT_NE(kept.data, lbd.descriptors().data);
}

TEST(CpuPath, NoLineGivesNoRow) {
  SwitchedLbd lbd = cpu_lbd(spec_of(5, 3));
  for (const auto& [dx, dy] :
       std::vector<std::pair<cv::Mat, cv::Mat>>{{cv::Mat(), cv::Mat()},
                                                {cv::Mat(0, 5, CV_8UC3), cv::Mat()},
                                                {gradient(CV_16SC1, 11), gradient(CV_16SC1, 12)}}) {
    const cv::Mat& descriptors = lbd.describe(dx, dy, {});
    EXPECT_EQ(descriptors.rows, 0);
    EXPECT_EQ(descriptors.cols, 40);
    EXPECT_EQ(descriptors.type(), CV_32FC1);
  }
}

TEST(CpuPath, SpecAndStateBeforeTheFirstCall) {
  const SwitchedLbd lbd(spec_of(5, 3), policy_of(BackendMode::kCpu));
  EXPECT_EQ(lbd.spec().bands, 5);
  EXPECT_EQ(lbd.spec().band_width, 3);
  EXPECT_EQ(lbd.backend(), Backend::kCpu);
  EXPECT_FALSE(lbd.choice().reason.empty());
  EXPECT_TRUE(lbd.descriptors().empty());
  EXPECT_EQ(LbdSpec().bands, 9);
  EXPECT_EQ(LbdSpec().band_width, 7);
}

TEST(CpuPath, OperationNameCarriesTheBandsAndTheirWidth) {
  EXPECT_EQ(lsfm::lbd_operation(LbdSpec()), "lbd.9x7");
  EXPECT_EQ(lsfm::lbd_operation(spec_of(5, 3)), "lbd.5x3");
}

TEST(CpuPath, SampledPixelsAreWholePixelsTimesTheRowsOfTheRegion) {
  EXPECT_EQ(lsfm::lbd_sampled_pixels(line(5.0F, 5.0F, 15.75F, 5.0F), LbdSpec()), 630U);
  EXPECT_EQ(lsfm::lbd_sampled_pixels(line(15.0F, 5.0F, 5.0F, 5.0F), spec_of(5, 3)), 150U);
  EXPECT_EQ(lsfm::lbd_sampled_pixels(line(5.0F, 5.0F, 5.75F, 5.0F), LbdSpec()), 0U);
}

TEST(CpuPath, EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy) {
  const cv::Mat dx = gradient(CV_16SC1, 13);
  const cv::Mat dy = gradient(CV_16SC1, 14);
  const std::vector<std::pair<BackendMode, std::string>> modes{
      {BackendMode::kCpu, "mode cpu"},
      {BackendMode::kCuda, "mode cuda requested but CUDA is unavailable"},
      {BackendMode::kAuto, "mode auto without a usable CUDA device"}};
  for (const auto& [mode, reason] : modes) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 1;
    SwitchedLbd lbd(LbdSpec(), policy, no_device());
    expect_same(lbd.describe(dx, dy, several_lines()), reference<short>(dx, dy, several_lines()));
    EXPECT_EQ(lbd.backend(), Backend::kCpu);
    EXPECT_EQ(lbd.choice().reason, reason);
  }
}

TEST(CpuPath, TheThresholdCountsTheSampledPixels) {
  const cv::Mat dx = gradient(CV_16SC1, 15);
  const cv::Mat dy = gradient(CV_16SC1, 16);
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 100;
  // One row of one pixel width, so a line samples as many pixels as its whole length.
  SwitchedLbd lbd(spec_of(1, 1), policy, usable_device());
  lbd.describe(dx, dy, {line(5.0F, 5.0F, 45.0F, 5.0F), line(5.0F, 9.0F, 64.75F, 9.0F)});
  EXPECT_EQ(lbd.backend(), Backend::kCpu);
  EXPECT_EQ(lbd.choice().reason, "mode auto, the size 99 is below the min_pixels 100");

  const Lines reaching{line(5.0F, 5.0F, 45.0F, 5.0F), line(5.0F, 9.0F, 65.0F, 9.0F)};
  expect_same(lbd.describe(dx, dy, reaching), reference<short>(dx, dy, reaching, spec_of(1, 1)));
  EXPECT_EQ(lbd.choice().reason.find("is below"), std::string::npos) << lbd.choice().reason;
#if !defined(LSFM_WITH_CUDA)
  EXPECT_EQ(lbd.backend(), Backend::kCpu);
  EXPECT_EQ(lbd.choice().reason, "this build has no CUDA LBD descriptor");
#endif

  // Every row of the region counts: 10 pixels long and 9 bands of 7 rows.
  policy.min_pixels = 631;
  SwitchedLbd rows(LbdSpec(), policy, usable_device());
  rows.describe(dx, dy, {line(5.0F, 40.0F, 15.0F, 40.0F)});
  EXPECT_EQ(rows.choice().reason, "mode auto, the size 630 is below the min_pixels 631");
}

TEST(CpuPath, TheCalibrationOfTheOperationDecides) {
  // The GPU is never faster in this calibration, for nine bands of width seven only.
  lsfm::Calibration calibration;
  calibration.set_samples("lbd.9x7", {{1000, 1.0, 2.0}});
  BackendContext context = usable_device();
  context.calibration = &calibration;
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 1;
  SwitchedLbd lbd(LbdSpec(), policy, context);
  lbd.describe(gradient(CV_16SC1, 17), gradient(CV_16SC1, 18), several_lines());
  EXPECT_EQ(lbd.backend(), Backend::kCpu);
  EXPECT_NE(lbd.choice().reason.find("calibration found no size"), std::string::npos) << lbd.choice().reason;
}

#if !defined(LSFM_WITH_CUDA)

TEST(CpuPath, ABuildWithoutCudaRunsOnTheCpuWhereCudaIsChosen) {
  const cv::Mat dx = gradient(CV_32FC1, 19);
  const cv::Mat dy = gradient(CV_32FC1, 20);
  SwitchedLbd lbd(LbdSpec(), policy_of(BackendMode::kCuda), usable_device());
  expect_same(lbd.describe(dx, dy, several_lines()), reference<float>(dx, dy, several_lines()));
  EXPECT_EQ(lbd.backend(), Backend::kCpu);
  EXPECT_EQ(lbd.choice().reason, "this build has no CUDA LBD descriptor");
}

#endif

TEST(CpuPath, NothingToSampleRunsOnTheCpuInEveryMode) {
  const cv::Mat dx = gradient(CV_16SC1, 21);
  const cv::Mat dy = gradient(CV_16SC1, 22);
  const Lines short_lines{line(40.0F, 40.0F, 40.6F, 40.3F), line(25.0F, 25.0F, 25.0F, 25.0F)};
  for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 0;
    for (const Lines& lines : {Lines(), short_lines}) {
      SwitchedLbd lbd(LbdSpec(), policy, usable_device());
      const cv::Mat& descriptors = lbd.describe(dx, dy, lines);
      EXPECT_EQ(descriptors.rows, static_cast<int>(lines.size()));
      EXPECT_EQ(lbd.backend(), Backend::kCpu);
      EXPECT_EQ(lbd.choice().reason, "there is no pixel to sample: no line is one pixel long or longer");
      if (!lines.empty()) expect_same(descriptors, reference<short>(dx, dy, lines));
    }
  }
}

TEST(CpuPath, BadSpecIsRefused) {
  const BackendPolicy policy = policy_of(BackendMode::kCpu);
  for (const int bad : {-1, 0, 101}) {
    SCOPED_TRACE(bad);
    EXPECT_THROW(SwitchedLbd(spec_of(bad, 7), policy), std::invalid_argument);
    EXPECT_THROW(SwitchedLbd(spec_of(9, bad), policy, no_device()), std::invalid_argument);
  }
  EXPECT_NO_THROW(SwitchedLbd(spec_of(100, 100), policy, no_device()));
}

TEST(CpuPath, BadImagesAreRefused) {
  SwitchedLbd lbd = cpu_lbd();
  const cv::Mat good = gradient(CV_16SC1, 23);
  const Lines one{line(10.0F, 20.0F, 60.0F, 20.0F)};
  const int sizes[] = {2, 3, 4};
  const std::vector<std::pair<cv::Mat, cv::Mat>> bad{
      {good, gradient(CV_32FC1, 24)},
      {gradient(CV_32FC1, 24), good},
      {good, gradient(CV_16SC1, 24, kHeight, kWidth - 1)},
      {good, gradient(CV_16SC1, 24, kHeight + 1, kWidth)},
      {cv::Mat::zeros(kHeight, kWidth, CV_8UC1), cv::Mat::zeros(kHeight, kWidth, CV_8UC1)},
      {cv::Mat::zeros(kHeight, kWidth, CV_64FC1), cv::Mat::zeros(kHeight, kWidth, CV_64FC1)},
      {cv::Mat::zeros(kHeight, kWidth, CV_16SC2), cv::Mat::zeros(kHeight, kWidth, CV_16SC2)},
      {cv::Mat(3, sizes, CV_16SC1, cv::Scalar(0)), cv::Mat(3, sizes, CV_16SC1, cv::Scalar(0))}};
  for (std::size_t i = 0; i != bad.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_THROW(lbd.describe(bad[i].first, bad[i].second, one), std::invalid_argument);
    // Images that do not fit are refused without a line too.
    EXPECT_THROW(lbd.describe(bad[i].first, bad[i].second, {}), std::invalid_argument);
  }
  EXPECT_THROW(lbd.describe(cv::Mat(), cv::Mat(), one), std::invalid_argument);
  EXPECT_THROW(lbd.describe(cv::Mat(0, 0, CV_16SC1), cv::Mat(0, 0, CV_16SC1), one), std::invalid_argument);
  EXPECT_THROW(lbd.describe(good, cv::Mat(), one), std::invalid_argument);
}

/// @brief Expect a line to be refused with its index in the message.
void expect_refused(const LineSegment2f& bad) {
  SwitchedLbd lbd = cpu_lbd();
  const cv::Mat dx = gradient(CV_16SC1, 25);
  try {
    lbd.describe(dx, dx, {line(10.0F, 20.0F, 60.0F, 20.0F), bad});
    ADD_FAILURE() << "the line was accepted";
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find("line 1 "), std::string::npos) << e.what();
  }
}

TEST(CpuPath, ALineThatIsNotFiniteIsRefused) {
  for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(),
                          -std::numeric_limits<float>::infinity()}) {
    SCOPED_TRACE(bad);
    // Normal x and y, distance from the origin, start and end along the line.
    expect_refused(LineSegment2f(bad, 1.0F, 20.0F, 0.0F, 10.0F));
    expect_refused(LineSegment2f(0.0F, bad, 20.0F, 0.0F, 10.0F));
    expect_refused(LineSegment2f(0.0F, 1.0F, bad, 0.0F, 10.0F));
    expect_refused(LineSegment2f(0.0F, 1.0F, 20.0F, bad, 10.0F));
    expect_refused(LineSegment2f(0.0F, 1.0F, 20.0F, 0.0F, bad));
  }
}

TEST(CpuPath, ALineWhoseRegionReachesTooFarIsRefused) {
  expect_refused(line(kLimit, 10.0F, kLimit + 16.0F, 10.0F));
  expect_refused(line(-kLimit, 10.0F, -kLimit - 16.0F, 10.0F));
  expect_refused(line(10.0F, kLimit, 10.0F, kLimit + 16.0F));
  expect_refused(line(10.0F, -kLimit, 10.0F, -kLimit - 16.0F));
  // Centered at the origin, and longer than the limit on either side.
  expect_refused(line(-2.0F * kLimit, 0.0F, 2.0F * kLimit, 0.0F));
  // A normal longer than one takes steps longer than a pixel, so a short line at the origin reaches as far.
  expect_refused(LineSegment2f(0.0F, 1e7F, 0.0F, -500.0F, 500.0F));
  expect_refused(LineSegment2f(1e7F, 0.0F, 0.0F, -500.0F, 500.0F));
  // Only the region's height goes past the limit: half of 63 rows is more than 20.
  expect_refused(line(0.0F, kLimit - 20.0F, 10.0F, kLimit - 20.0F));

  const cv::Mat dx = gradient(CV_16SC1, 26);
  const Lines far{line(kLimit - 100.0F, 10.0F, kLimit - 90.0F, 10.0F),
                  line(10.0F, -kLimit + 100.0F, 10.0F, -kLimit + 90.0F)};
  SwitchedLbd lbd = cpu_lbd();
  expect_same(lbd.describe(dx, dx, far), reference<short>(dx, dx, far));
}

#if defined(LSFM_WITH_CUDA)

/// @brief Whether a device test can run. Without a device it is skipped, or fails on a machine that must have one.
bool have_device() {
  if (lsfm::cuda_available(0)) return true;
  if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
    ADD_FAILURE() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
  } else {
    [] { GTEST_SKIP() << "no CUDA device"; }();
  }
  return false;
}

/// @brief Random lines, their ends up to 60 pixels outside an image.
Lines random_lines(int count, const cv::Size& size, std::uint64_t seed) {
  cv::RNG rng(seed);
  const auto x = [&] { return rng.uniform(-60.0F, static_cast<float>(size.width) + 60.0F); };
  const auto y = [&] { return rng.uniform(-60.0F, static_cast<float>(size.height) + 60.0F); };
  Lines lines;
  for (int i = 0; i != count; ++i) {
    const float x1 = x();
    const float y1 = y();
    // Every tenth line is around a pixel long, or shorter.
    lines.push_back(i % 10 == 0 ? line(x1, y1, x1 + rng.uniform(-1.5F, 1.5F), y1) : line(x1, y1, x(), y()));
  }
  return lines;
}

SwitchedLbd cuda_lbd(const LbdSpec& spec = LbdSpec()) { return SwitchedLbd(spec, policy_of(BackendMode::kCuda)); }

/// @brief Describe on the device and expect every value to be the CPU's.
void expect_device_equals_cpu(SwitchedLbd& device, const cv::Mat& dx, const cv::Mat& dy, const Lines& lines) {
  SwitchedLbd host = cpu_lbd(device.spec());
  const cv::Mat& actual = device.describe(dx, dy, lines);
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  expect_same(actual, host.describe(dx, dy, lines));
}

TEST(DevicePath, DeviceMatchesCpu) {
  if (!have_device()) return;
  const cv::Size size(640, 480);
  for (const int type : {CV_16SC1, CV_32FC1}) {
    SCOPED_TRACE(type == CV_16SC1 ? "short" : "float");
    const cv::Mat dx = gradient(type, 31, size.height, size.width);
    const cv::Mat dy = gradient(type, 32, size.height, size.width);
    for (const auto& [bands, width, count] :
         std::vector<std::tuple<int, int, int>>{{9, 7, 2000}, {5, 3, 500}, {1, 1, 500}, {1, 100, 50}, {100, 1, 50}}) {
      SCOPED_TRACE(std::to_string(bands) + "x" + std::to_string(width));
      SwitchedLbd device = cuda_lbd(spec_of(bands, width));
      expect_device_equals_cpu(device, dx, dy, random_lines(count, size, 33));
      expect_device_equals_cpu(device, dx, dy, several_lines());
    }
  }
}

TEST(DevicePath, OneDescriptorFollowsChangingImagesAndLines) {
  if (!have_device()) return;
  SwitchedLbd device = cuda_lbd();
  for (const auto& [rows, cols, count] :
       std::vector<std::tuple<int, int, int>>{{100, 130, 40}, {50, 33, 1}, {1, 1, 20}, {200, 301, 90}}) {
    SCOPED_TRACE(std::to_string(cols) + "x" + std::to_string(rows) + ", " + std::to_string(count) + " lines");
    // The first line is long enough to be sampled.
    Lines lines{line(1.0F, 1.0F, 30.0F, 12.0F)};
    const Lines more = random_lines(count, cv::Size(cols, rows), 34);
    lines.insert(lines.end(), more.begin(), more.end());
    expect_device_equals_cpu(device, gradient(CV_16SC1, 35, rows, cols), gradient(CV_16SC1, 36, rows, cols), lines);
    expect_device_equals_cpu(device, gradient(CV_32FC1, 37, rows, cols), gradient(CV_32FC1, 38, rows, cols), lines);
  }
}

TEST(DevicePath, RegionsOfLargerImagesAreDescribed) {
  if (!have_device()) return;
  const cv::Rect region(11, 7, kWidth, kHeight);
  const cv::Mat dx = gradient(CV_16SC1, 39, 100, 120)(region);
  const cv::Mat dy = gradient(CV_16SC1, 40, 100, 120)(region);
  SwitchedLbd device = cuda_lbd();
  expect_device_equals_cpu(device, dx, dy, several_lines());
}

TEST(DevicePath, LinesBeyondOneLaunchAreDescribed) {
  if (!have_device()) return;
  // A launch takes 2^20 rows, which 105 lines of 100 bands of 100 rows exceed.
  Lines lines;
  for (int i = 0; i != 230; ++i) {
    const float y = 5.0F + 0.3F * static_cast<float>(i);
    lines.push_back(line(10.0F, y, 14.0F, y));
  }
  SwitchedLbd device = cuda_lbd(spec_of(100, 100));
  expect_device_equals_cpu(device, gradient(CV_16SC1, 41), gradient(CV_16SC1, 42), lines);
}

TEST(DevicePath, ADeviceErrorRunsOnTheCpuAndSaysSo) {
  const cv::Mat dx = gradient(CV_16SC1, 43);
  const cv::Mat dy = gradient(CV_16SC1, 44);
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;  // No machine has this many devices, so using it fails.
  SwitchedLbd lbd(LbdSpec(), policy, usable_device());
  // Twice: the failure leaves no state behind that the next call would trip over.
  for (int call = 0; call != 2; ++call) {
    expect_same(lbd.describe(dx, dy, several_lines()), reference<short>(dx, dy, several_lines()));
    EXPECT_EQ(lbd.backend(), Backend::kCpu);
    const std::string& reason = lbd.choice().reason;
    EXPECT_EQ(reason.rfind("the device failed (", 0), 0U) << reason;
    EXPECT_NE(reason.find("); ran on the CPU"), std::string::npos) << reason;
  }
}

#endif

}  // namespace
