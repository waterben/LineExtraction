/// @file test_switched_lr_descriptor.cpp
/// @brief Tests of the left-right descriptor that follows the backend policy

#include <geometry/line.hpp>
#include <gpu/calibration.hpp>
#include <gpu/environment.hpp>
#include <gpu/lr_descriptor.hpp>
#include <lfd/LRDescriptor.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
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
using lsfm::LineSegment2f;
using lsfm::LrSpec;
using lsfm::SwitchedLrDescriptor;
using Lines = std::vector<LineSegment2f>;

constexpr int kWidth = 96;
constexpr int kHeight = 80;
constexpr float kLimit = 16777216.0F;  // 2^24

/// @brief The three images a descriptor reads.
struct Images {
  cv::Mat gx{};
  cv::Mat gy{};
  cv::Mat img{};

  Images operator()(const cv::Rect& region) const { return {gx(region), gy(region), img(region)}; }
};

cv::Mat random_image(int type, double low, double high, std::uint64_t seed, int rows, int cols) {
  cv::Mat m(rows, cols, type);
  cv::RNG rng(seed);
  rng.fill(m, cv::RNG::UNIFORM, low, high);
  return m;
}

/// @brief Random images: `short` gradients and a `uchar` image, or all `float`.
Images images_of(bool integers, std::uint64_t seed, int rows = kHeight, int cols = kWidth) {
  const int gradient = integers ? CV_16SC1 : CV_32FC1;
  return {random_image(gradient, -1020.0, 1020.0, seed, rows, cols),
          random_image(gradient, -1020.0, 1020.0, seed + 1000, rows, cols),
          random_image(integers ? CV_8UC1 : CV_32FC1, 0.0, 255.0, seed + 2000, rows, cols)};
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

LrSpec spec_of(float pos, float step_dir, float lstep) {
  LrSpec spec;
  spec.pos = pos;
  spec.step_dir = step_dir;
  spec.lstep = lstep;
  return spec;
}

/// @brief The default, rows further out, rows towards the line, overlapping rows, and finer and coarser steps.
const std::vector<LrSpec> kSpecs{LrSpec(),
                                 spec_of(-2.5F, 1.0F, 1.0F),
                                 spec_of(4.0F, -1.0F, 1.0F),
                                 spec_of(0.0F, 0.0F, 1.0F),
                                 spec_of(-1.0F, 0.5F, 0.7F),
                                 spec_of(1.0F, 1.0F, 3.0F)};

std::string text(const LrSpec& spec) {
  return "pos " + std::to_string(spec.pos) + ", step_dir " + std::to_string(spec.step_dir) + ", lstep " +
         std::to_string(spec.lstep);
}

SwitchedLrDescriptor cpu_lr(const LrSpec& spec = LrSpec()) { return {spec, policy_of(BackendMode::kCpu), no_device()}; }

/// @brief What `FdcGenericLR` of `lib_lfd` gives for the same input.
template <class G, class I>
cv::Mat reference_as(const Images& images, const Lines& lines, const LrSpec& spec) {
  using Helper =
      lsfm::GchGradImgInterpolate<float, 3, 2, lsfm::RotationAlign<float>, lsfm::FastRoundNearestInterpolator<float, G>,
                                  lsfm::FastRoundNearestInterpolator<float, I>>;
  lsfm::FdcGenericLR<float, lsfm::LineSegment<float>, Helper> creator(
      {{"gx", images.gx}, {"gy", images.gy}, {"img", images.img}}, spec.pos, spec.step_dir, spec.lstep);
  cv::Mat descriptors;
  creator.createMat(lines, descriptors);
  return descriptors;
}

cv::Mat reference(const Images& images, const Lines& lines, const LrSpec& spec = LrSpec()) {
  return images.gx.type() == CV_16SC1 ? reference_as<short, uchar>(images, lines, spec)
                                      : reference_as<float, float>(images, lines, spec);
}

cv::Mat describe(SwitchedLrDescriptor& lr, const Images& images, const Lines& lines) {
  return lr.describe(images.gx, images.gy, images.img, lines);
}

/// @brief Expect the same matrix value by value, a value that is not a number matching one that is not either.
/// With fast-math, as `--config=release` builds, the CPU rounds differently than the device, and a sample right between
/// two pixels can be read from either: at most one value in a hundred may differ by more than the last digits, and by
/// no more than a tenth.
void expect_same(const cv::Mat& actual, const cv::Mat& expected) {
  ASSERT_EQ(actual.type(), expected.type());
  ASSERT_EQ(actual.rows, expected.rows);
  ASSERT_EQ(actual.cols, expected.cols);
  [[maybe_unused]] std::size_t off = 0;
  for (int row = 0; row != actual.rows; ++row) {
    for (int col = 0; col != actual.cols; ++col) {
      const float a = actual.at<float>(row, col);
      const float e = expected.at<float>(row, col);
      if (std::isnan(e)) {
        ASSERT_TRUE(std::isnan(a)) << "line " << row << ", value " << col;
      } else {
#if defined(LSFM_FAST_MATH)
        const float scale = std::max(1.0F, std::abs(e));
        ASSERT_NEAR(a, e, 0.1F * scale) << "line " << row << ", value " << col;
        if (std::abs(a - e) > 1e-5F * scale) ++off;
#else
        ASSERT_EQ(a, e) << "line " << row << ", value " << col;
#endif
      }
    }
  }
#if defined(LSFM_FAST_MATH)
  EXPECT_LE(off, actual.total() / 100) << "of " << actual.total() << " values";
#endif
}

TEST(CpuPath, BothKindsOfImagesGiveTheDescriptorsOfFdcGenericLR) {
  for (const bool integers : {true, false}) {
    SCOPED_TRACE(integers ? "short and uchar" : "float");
    const Images images = images_of(integers, 1);
    for (const LrSpec& spec : kSpecs) {
      SCOPED_TRACE(text(spec));
      SwitchedLrDescriptor lr = cpu_lr(spec);
      const cv::Mat descriptors = describe(lr, images, several_lines());
      EXPECT_EQ(descriptors.data, lr.descriptors().data);
      EXPECT_EQ(descriptors.cols, SwitchedLrDescriptor::kValues);
      expect_same(descriptors, reference(images, several_lines(), spec));
      // The comparison is not one of values that are all not a number.
      EXPECT_TRUE(cv::checkRange(descriptors.row(0)));
    }
  }
}

TEST(CpuPath, TheDefaultIsThatOfTheMatchers) {
  // The type StereoLineMatcher and MotionLineMatcher use by default, with its default arguments.
  const Images images = images_of(true, 2);
  lsfm::FdcGenericLR<float, lsfm::LineSegment<float>, lsfm::GchGradImgInterpolate<float>> creator(
      {{"gx", images.gx}, {"gy", images.gy}, {"img", images.img}});
  cv::Mat expected;
  creator.createMat(several_lines(), expected);
  SwitchedLrDescriptor lr = cpu_lr();
  expect_same(describe(lr, images, several_lines()), expected);
}

TEST(CpuPath, RegionsOfLargerImagesAreDescribed) {
  const Images images = images_of(true, 3, 100, 120)(cv::Rect(11, 7, kWidth, kHeight));
  SwitchedLrDescriptor lr = cpu_lr();
  expect_same(describe(lr, images, several_lines()),
              reference({images.gx.clone(), images.gy.clone(), images.img.clone()}, several_lines()));
}

TEST(CpuPath, AKeptResultDoesNotChange) {
  SwitchedLrDescriptor lr = cpu_lr();
  const cv::Mat kept = describe(lr, images_of(true, 4), several_lines());
  const cv::Mat copy = kept.clone();
  // Another input of the same number of lines, so the result has the same size.
  describe(lr, images_of(true, 5), several_lines());
  expect_same(kept, copy);
  EXPECT_NE(kept.data, lr.descriptors().data);
}

TEST(CpuPath, NoLineGivesNoRow) {
  SwitchedLrDescriptor lr = cpu_lr();
  for (const Images& images : {Images(), Images{cv::Mat(0, 5, CV_8UC3), cv::Mat(), cv::Mat()}, images_of(true, 6)}) {
    const cv::Mat descriptors = describe(lr, images, {});
    EXPECT_EQ(descriptors.rows, 0);
    EXPECT_EQ(descriptors.cols, 40);
    EXPECT_EQ(descriptors.type(), CV_32FC1);
  }
}

TEST(CpuPath, SpecAndStateBeforeTheFirstCall) {
  const SwitchedLrDescriptor lr(spec_of(-2.0F, 0.5F, 3.0F), policy_of(BackendMode::kCpu));
  EXPECT_EQ(lr.spec().pos, -2.0F);
  EXPECT_EQ(lr.spec().step_dir, 0.5F);
  EXPECT_EQ(lr.spec().lstep, 3.0F);
  EXPECT_EQ(lr.backend(), Backend::kCpu);
  EXPECT_EQ(lr.choice().reason, "nothing described yet");
  EXPECT_TRUE(lr.descriptors().empty());
  EXPECT_EQ(LrSpec().pos, 2.0F);
  EXPECT_EQ(LrSpec().step_dir, 1.0F);
  EXPECT_EQ(LrSpec().lstep, 1.0F);
  EXPECT_EQ(lsfm::lr_operation(), "lr.grad_img");
}

TEST(CpuPath, SampledPositionsAreTheStepsOfFourRows) {
  EXPECT_EQ(lsfm::lr_sampled_positions(line(5.0F, 5.0F, 15.75F, 5.0F), LrSpec()), 40U);
  EXPECT_EQ(lsfm::lr_sampled_positions(line(15.0F, 5.0F, 5.0F, 5.0F), spec_of(0.0F, 1.0F, 3.0F)), 12U);
  EXPECT_EQ(lsfm::lr_sampled_positions(line(15.0F, 5.0F, 5.0F, 5.0F), spec_of(0.0F, 1.0F, 0.5F)), 80U);
  // Shorter than a pixel counts as a pixel, and a step longer than the line gives no position.
  EXPECT_EQ(lsfm::lr_sampled_positions(line(5.0F, 5.0F, 5.25F, 5.0F), LrSpec()), 4U);
  EXPECT_EQ(lsfm::lr_sampled_positions(line(5.0F, 5.0F, 15.0F, 5.0F), spec_of(0.0F, 1.0F, 10.5F)), 0U);
  // The whole pixels count: a step of 10.5 fits into the length of 10.75, not into its 10 pixels.
  EXPECT_EQ(lsfm::lr_sampled_positions(line(5.0F, 5.0F, 15.75F, 5.0F), spec_of(0.0F, 1.0F, 10.5F)), 0U);
  // 2^30 positions a row, twice as many of which do not fit into an int.
  EXPECT_EQ(lsfm::lr_sampled_positions(line(0.0F, 5.0F, 64.0F, 5.0F), spec_of(0.0F, 1.0F, 1.0F / 16777216.0F)),
            std::uint64_t{1} << 32U);
}

TEST(CpuPath, EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy) {
  const Images images = images_of(true, 7);
  const std::vector<std::pair<BackendMode, std::string>> modes{
      {BackendMode::kCpu, "mode cpu"},
      {BackendMode::kCuda, "mode cuda requested but CUDA is unavailable"},
      {BackendMode::kAuto, "mode auto without a usable CUDA device"}};
  for (const auto& [mode, reason] : modes) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 1;
    SwitchedLrDescriptor lr(LrSpec(), policy, no_device());
    expect_same(describe(lr, images, several_lines()), reference(images, several_lines()));
    EXPECT_EQ(lr.backend(), Backend::kCpu);
    EXPECT_EQ(lr.choice().reason, reason);
  }
}

TEST(CpuPath, TheThresholdCountsTheSampledPositions) {
  const Images images = images_of(true, 8);
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 400;
  SwitchedLrDescriptor lr(LrSpec(), policy, usable_device());
  describe(lr, images, {line(5.0F, 5.0F, 45.0F, 5.0F), line(5.0F, 9.0F, 64.75F, 9.0F)});
  EXPECT_EQ(lr.backend(), Backend::kCpu);
  EXPECT_EQ(lr.choice().reason, "mode auto, the size 396 is below the min_pixels 400");

  const Lines reaching{line(5.0F, 5.0F, 45.0F, 5.0F), line(5.0F, 9.0F, 65.0F, 9.0F)};
  expect_same(describe(lr, images, reaching), reference(images, reaching));
#if defined(LSFM_WITH_CUDA)
  // The stand-in device may not exist: the call then tried it and fell back.
  if (lr.backend() != Backend::kCuda) {
    EXPECT_EQ(lr.choice().reason.rfind("the device failed (", 0), 0U) << lr.choice().reason;
  }
#else
  EXPECT_EQ(lr.backend(), Backend::kCpu);
  EXPECT_EQ(lr.choice().reason, "this build has no CUDA left-right descriptor");
#endif
}

TEST(CpuPath, TheCalibrationOfTheOperationDecides) {
  // The GPU is never faster in this calibration.
  lsfm::Calibration calibration;
  calibration.set_samples("lr.grad_img", {{1000, 1.0, 2.0}});
  BackendContext context = usable_device();
  context.calibration = &calibration;
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 1;
  SwitchedLrDescriptor lr(LrSpec(), policy, context);
  describe(lr, images_of(true, 9), several_lines());
  EXPECT_EQ(lr.backend(), Backend::kCpu);
  EXPECT_NE(lr.choice().reason.find("calibration found no size"), std::string::npos) << lr.choice().reason;
}

#if !defined(LSFM_WITH_CUDA)

TEST(CpuPath, ABuildWithoutCudaRunsOnTheCpuWhereCudaIsChosen) {
  const Images images = images_of(false, 10);
  SwitchedLrDescriptor lr(LrSpec(), policy_of(BackendMode::kCuda), usable_device());
  expect_same(describe(lr, images, several_lines()), reference(images, several_lines()));
  EXPECT_EQ(lr.backend(), Backend::kCpu);
  EXPECT_EQ(lr.choice().reason, "this build has no CUDA left-right descriptor");
}

#endif

TEST(CpuPath, NothingToSampleRunsOnTheCpuInEveryMode) {
  const Images images = images_of(true, 11);
  const LrSpec coarse = spec_of(-1.0F, 1.0F, 1000.0F);
  for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 0;
    for (const Lines& lines : {Lines(), several_lines()}) {
      SwitchedLrDescriptor lr(coarse, policy, usable_device());
      const cv::Mat descriptors = describe(lr, images, lines);
      EXPECT_EQ(descriptors.rows, static_cast<int>(lines.size()));
      EXPECT_EQ(lr.backend(), Backend::kCpu);
      EXPECT_EQ(lr.choice().reason, "there is no position to sample: no line's length in whole pixels reaches lstep");
      if (!lines.empty()) expect_same(descriptors, reference(images, lines, coarse));
    }
  }
}

TEST(CpuPath, BadSpecIsRefused) {
  const BackendPolicy policy = policy_of(BackendMode::kCpu);
  for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
    SCOPED_TRACE(bad);
    EXPECT_THROW(SwitchedLrDescriptor(spec_of(bad, 1.0F, 1.0F), policy), std::invalid_argument);
    EXPECT_THROW(SwitchedLrDescriptor(spec_of(1.0F, bad, 1.0F), policy, no_device()), std::invalid_argument);
    EXPECT_THROW(SwitchedLrDescriptor(spec_of(1.0F, 1.0F, bad), policy, no_device()), std::invalid_argument);
  }
  for (const float bad : {0.0F, -1.0F}) {
    SCOPED_TRACE(bad);
    EXPECT_THROW(SwitchedLrDescriptor(spec_of(1.0F, 1.0F, bad), policy, no_device()), std::invalid_argument);
  }
}

TEST(CpuPath, BadImagesAreRefused) {
  SwitchedLrDescriptor lr = cpu_lr();
  const Images good = images_of(true, 12);
  const Images floats = images_of(false, 12);
  const Images smaller = images_of(true, 12, kHeight, kWidth - 1);
  const Lines one{line(10.0F, 20.0F, 60.0F, 20.0F)};
  const int sizes[] = {2, 3, 4};
  const cv::Mat volume(3, sizes, CV_32FC1, cv::Scalar(0));
  const cv::Mat doubles = cv::Mat::zeros(kHeight, kWidth, CV_64FC1);
  const std::vector<Images> bad{{floats.gx, good.gy, good.img},
                                {good.gx, floats.gy, good.img},
                                {good.gx, good.gy, floats.img},
                                {floats.gx, floats.gy, good.img},
                                {good.gx, good.gy, good.gx},
                                {doubles, doubles, doubles},
                                {volume, volume, volume},
                                {smaller.gx, good.gy, good.img},
                                {good.gx, smaller.gy, good.img},
                                {good.gx, good.gy, smaller.img},
                                {good.gx, good.gy, images_of(true, 12, kHeight + 1, kWidth).img}};
  for (std::size_t i = 0; i != bad.size(); ++i) {
    SCOPED_TRACE(i);
    EXPECT_THROW(describe(lr, bad[i], one), std::invalid_argument);
    // Images that do not fit are refused without a line too.
    EXPECT_THROW(describe(lr, bad[i], {}), std::invalid_argument);
  }
  EXPECT_THROW(describe(lr, Images(), one), std::invalid_argument);
  EXPECT_THROW(describe(lr, {cv::Mat(0, 0, CV_16SC1), cv::Mat(0, 0, CV_16SC1), cv::Mat(0, 0, CV_8UC1)}, one),
               std::invalid_argument);
  EXPECT_THROW(describe(lr, {good.gx, good.gy, cv::Mat()}, one), std::invalid_argument);
}

/// @brief Expect a line to be refused with its index in the message: 1, or 0 where the spec makes the good line before
/// it a bad one too.
void expect_refused(const LineSegment2f& bad, const LrSpec& spec = LrSpec(), int index = 1) {
  SwitchedLrDescriptor lr = cpu_lr(spec);
  try {
    describe(lr, images_of(true, 13), {line(10.0F, 20.0F, 60.0F, 20.0F), bad});
    ADD_FAILURE() << "the line was accepted";
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find("SwitchedLrDescriptor got line " + std::to_string(index) + " "),
              std::string::npos)
        << e.what();
  }
}

TEST(CpuPath, ALineThatIsNotFiniteIsRefused) {
  for (const float bad : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
    SCOPED_TRACE(bad);
    // Normal x and y, distance from the origin, start and end along the line.
    expect_refused(LineSegment2f(bad, 1.0F, 20.0F, 0.0F, 10.0F));
    expect_refused(LineSegment2f(0.0F, bad, 20.0F, 0.0F, 10.0F));
    expect_refused(LineSegment2f(0.0F, 1.0F, bad, 0.0F, 10.0F));
    expect_refused(LineSegment2f(0.0F, 1.0F, 20.0F, bad, 10.0F));
    expect_refused(LineSegment2f(0.0F, 1.0F, 20.0F, 0.0F, bad));
  }
}

TEST(CpuPath, ALineWhoseRowsReachTooFarIsRefused) {
  expect_refused(line(kLimit, 10.0F, kLimit + 16.0F, 10.0F));
  expect_refused(line(10.0F, -kLimit, 10.0F, -kLimit - 16.0F));
  expect_refused(line(-2.0F * kLimit, 0.0F, 2.0F * kLimit, 0.0F));
  // Only the rows' offset, or their distance, goes past the limit.
  const LineSegment2f near = line(10.0F, 20.0F, 20.0F, 20.0F);
  expect_refused(near, spec_of(-kLimit, 1.0F, 1.0F), 0);
  expect_refused(near, spec_of(-1.0F, kLimit / 2.0F, 1.0F), 0);

  const Images images = images_of(true, 14);
  const Lines far{line(kLimit - 100.0F, 10.0F, kLimit - 90.0F, 10.0F),
                  line(10.0F, -kLimit + 100.0F, 10.0F, -kLimit + 90.0F)};
  SwitchedLrDescriptor lr = cpu_lr();
  expect_same(describe(lr, images, far), reference(images, far));
}

TEST(CpuPath, AStepThatGivesTooManyPositionsIsRefused) {
  // In steps of 2^-18 a row of 64 pixels has 2^24 positions: the 50 pixels of the line before it are fewer, 74 more.
  expect_refused(line(10.0F, 20.0F, 84.0F, 20.0F), spec_of(-1.0F, 1.0F, 1.0F / 262144.0F));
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

/// @brief Describe on the device and expect every value to be the CPU's.
void expect_device_equals_cpu(SwitchedLrDescriptor& device, const Images& images, const Lines& lines) {
  SwitchedLrDescriptor host = cpu_lr(device.spec());
  const cv::Mat actual = describe(device, images, lines);
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  expect_same(actual, describe(host, images, lines));
}

SwitchedLrDescriptor cuda_lr(const LrSpec& spec = LrSpec()) {
  return SwitchedLrDescriptor(spec, policy_of(BackendMode::kCuda));
}

TEST(DevicePath, DeviceMatchesCpu) {
  if (!have_device()) return;
  const cv::Size size(640, 480);
  for (const bool integers : {true, false}) {
    SCOPED_TRACE(integers ? "short and uchar" : "float");
    const Images images = images_of(integers, 21, size.height, size.width);
    for (const LrSpec& spec : kSpecs) {
      SCOPED_TRACE(text(spec));
      SwitchedLrDescriptor device = cuda_lr(spec);
      expect_device_equals_cpu(device, images, random_lines(3000, size, 22));
      expect_device_equals_cpu(device, images, several_lines());
    }
  }
}

TEST(DevicePath, OneDescriptorFollowsChangingImagesAndLines) {
  if (!have_device()) return;
  SwitchedLrDescriptor device = cuda_lr();
  for (const auto& [rows, cols, count] :
       std::vector<std::tuple<int, int, int>>{{100, 130, 40}, {50, 33, 1}, {1, 1, 20}, {200, 301, 90}}) {
    SCOPED_TRACE(std::to_string(cols) + "x" + std::to_string(rows) + ", " + std::to_string(count) + " lines");
    const Lines lines = random_lines(count, cv::Size(cols, rows), 23);
    expect_device_equals_cpu(device, images_of(true, 24, rows, cols), lines);
    expect_device_equals_cpu(device, images_of(false, 25, rows, cols), lines);
  }
}

TEST(DevicePath, RegionsOfLargerImagesAreDescribed) {
  if (!have_device()) return;
  SwitchedLrDescriptor device = cuda_lr();
  expect_device_equals_cpu(device, images_of(true, 26, 100, 120)(cv::Rect(11, 7, kWidth, kHeight)), several_lines());
}

TEST(DevicePath, FloatImagesMayHoldInfinityAndNoNumber) {
  if (!have_device()) return;
  Images images = images_of(false, 29);
  images.gx.at<float>(20, 30) = std::numeric_limits<float>::quiet_NaN();
  images.gy.at<float>(40, 40) = -std::numeric_limits<float>::infinity();
  images.img.at<float>(30, 50) = std::numeric_limits<float>::infinity();
  SwitchedLrDescriptor device = cuda_lr();
  expect_device_equals_cpu(device, images, random_lines(300, cv::Size(kWidth, kHeight), 30));
}

TEST(DevicePath, LinesBeyondOneLaunchAreDescribed) {
  if (!have_device()) return;
  // A launch takes 2^20 rows, those of 262144 lines.
  Lines lines;
  for (int i = 0; i != 300000; ++i) {
    const float y = 0.00025F * static_cast<float>(i);
    lines.push_back(line(10.0F, y, 13.0F, y));
  }
  SwitchedLrDescriptor device = cuda_lr();
  expect_device_equals_cpu(device, images_of(true, 27), lines);
}

TEST(DevicePath, ADeviceErrorRunsOnTheCpuAndSaysSo) {
  const Images images = images_of(true, 28);
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;  // No machine has this many devices, so using it fails.
  SwitchedLrDescriptor lr(LrSpec(), policy, usable_device());
  // Twice: the failure leaves no state behind that the next call would trip over.
  for (int call = 0; call != 2; ++call) {
    expect_same(describe(lr, images, several_lines()), reference(images, several_lines()));
    EXPECT_EQ(lr.backend(), Backend::kCpu);
    const std::string& reason = lr.choice().reason;
    EXPECT_EQ(reason.rfind("the device failed (", 0), 0U) << reason;
    EXPECT_NE(reason.find("); ran on the CPU"), std::string::npos) << reason;
  }
}

#endif

}  // namespace
