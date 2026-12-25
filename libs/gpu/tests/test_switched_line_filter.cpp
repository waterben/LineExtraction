//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_switched_line_filter.cpp
/// @brief Tests of the stereo and the motion line filter that follow the backend policy

#include <geometry/line.hpp>
#include <gpu/calibration.hpp>
#include <gpu/environment.hpp>
#include <gpu/line_filter.hpp>
#include <lfd/FeatureDescriptor.hpp>
#include <lfd/FeatureMatcher.hpp>
#include <lfd/MotionLineFilter.hpp>
#include <lfd/StereoLineFilter.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::LinePairs;
using lsfm::LineSegment2f;
using lsfm::MotionFilterSpec;
using lsfm::StereoFilterSpec;
using lsfm::SwitchedMotionLineFilter;
using lsfm::SwitchedStereoLineFilter;
using lsfm::Vec2f;
using Lines = std::vector<LineSegment2f>;
using Pairs = std::vector<std::pair<int, int>>;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
constexpr float kInfinity = std::numeric_limits<float>::infinity();
constexpr float kLimit = 16777216.0F;  // 2^24

constexpr int kWidth = 640;
constexpr int kHeight = 480;

LineSegment2f line(float x1, float y1, float x2, float y2) { return LineSegment2f(lsfm::Vec4f(x1, y1, x2, y2)); }

Lines shifted(const Lines& lines, float x, float y) {
  Lines result;
  for (const LineSegment2f& l : lines) {
    const Vec2f a = l.startPoint();
    const Vec2f b = l.endPoint();
    result.push_back(line(a.x() + x, a.y() + y, b.x() + x, b.y() + y));
  }
  return result;
}

/// @brief Random lines of any direction, their ends up to `margin` pixels outside the image.
Lines random_lines(int count, std::uint64_t seed, float margin) {
  cv::RNG rng(seed);
  Lines lines;
  while (static_cast<int>(lines.size()) != count) {
    const float x = rng.uniform(-margin, static_cast<float>(kWidth) + margin);
    const float y = rng.uniform(-margin, static_cast<float>(kHeight) + margin);
    const float length = rng.uniform(1.0F, 150.0F);
    const float angle = rng.uniform(0.0F, 6.2831853F);
    const float x2 = x + length * std::cos(angle);
    const float y2 = y + length * std::sin(angle);
    if (x2 < static_cast<float>(kWidth) + margin && y2 < static_cast<float>(kHeight) + margin) {
      lines.push_back(line(x, y, x2, y2));
    }
  }
  return lines;
}

/// @brief Lines and a second view of them: moved copies, turned a little, then as many lines of their own.
struct TwoViews {
  Lines first{};
  Lines second{};
};

TwoViews two_views(int count, std::uint64_t seed, float margin) {
  TwoViews views;
  views.first = random_lines(count, seed, margin);
  cv::RNG rng(seed + 1);
  for (const LineSegment2f& l : views.first) {
    const Vec2f a = l.startPoint();
    const Vec2f b = l.endPoint();
    const float x = rng.uniform(-30.0F, 0.0F);
    views.second.push_back(line(a.x() + x, a.y() + rng.uniform(-3.0F, 0.0F), b.x() + x, b.y()));
  }
  const Lines others = random_lines(count, seed + 2, margin);
  views.second.insert(views.second.end(), others.begin(), others.end());
  return views;
}

StereoFilterSpec stereo_spec(float max_disparity = 10000.0F, float angle_th = 45.0F, float min_y_overlap = 0.5F) {
  StereoFilterSpec spec;
  spec.height = kHeight;
  spec.max_disparity = max_disparity;
  spec.angle_th = angle_th;
  spec.min_y_overlap = min_y_overlap;
  return spec;
}

MotionFilterSpec motion_spec(float angle_th = 5.0F, float max_distance = 200.0F) {
  MotionFilterSpec spec;
  spec.width = kWidth;
  spec.height = kHeight;
  spec.angle_th = angle_th;
  spec.max_distance = max_distance;
  return spec;
}

/// @brief The defaults, a small disparity, narrow and wide angles, and a small and a full overlap.
const std::vector<StereoFilterSpec> kStereoSpecs{stereo_spec(), stereo_spec(40.0F, 5.0F), stereo_spec(0.0F),
                                                 stereo_spec(200.0F, 360.0F, 0.01F), stereo_spec(200.0F, 20.0F, 1.0F)};

/// @brief The defaults, narrow and wide angles, and small distances and none.
const std::vector<MotionFilterSpec> kMotionSpecs{
    motion_spec(),      motion_spec(0.0F),         motion_spec(5.5F, 25.0F), motion_spec(29.0F, 0.0F),
    motion_spec(29.0F), motion_spec(29.0F, 50.0F), motion_spec(400.0F),      motion_spec(400.0F, 0.0F)};

std::string text(const StereoFilterSpec& spec) {
  return "disparity " + std::to_string(spec.max_disparity) + ", angle " + std::to_string(spec.angle_th) + ", overlap " +
         std::to_string(spec.min_y_overlap);
}

std::string text(const MotionFilterSpec& spec) {
  return "angle " + std::to_string(spec.angle_th) + ", distance " + std::to_string(spec.max_distance);
}

BackendPolicy policy_of(BackendMode mode) {
  BackendPolicy policy;
  policy.mode = mode;
  return policy;
}

BackendContext context_with(bool device) {
  BackendContext context;
  context.cuda_usable = device;
  return context;
}

SwitchedStereoLineFilter cpu_stereo(const StereoFilterSpec& spec = stereo_spec()) {
  return {spec, policy_of(BackendMode::kCpu), context_with(false)};
}

SwitchedMotionLineFilter cpu_motion(const MotionFilterSpec& spec = motion_spec()) {
  return {spec, policy_of(BackendMode::kCpu), context_with(false)};
}

/// @brief The pairs of a list, in its order.
Pairs indices(const LinePairs& list) {
  Pairs pairs;
  for (const auto& match : list) pairs.emplace_back(match.queryIdx, match.matchIdx);
  return pairs;
}

/// @brief The pairs of a list of `lib_lfd`, sorted.
Pairs sorted(const LinePairs& list) {
  Pairs pairs = indices(list);
  std::sort(pairs.begin(), pairs.end());
  return pairs;
}

Pairs stereo_reference(const Lines& left, const Lines& right, const StereoFilterSpec& spec) {
  lsfm::StereoLineFilter<float, Lines> filter(spec.height, spec.max_disparity, spec.angle_th, spec.min_y_overlap);
  LinePairs pairs;
  std::vector<int> left_counts;
  std::vector<int> right_counts;
  filter.create(left, right, pairs, left_counts, right_counts);
  return sorted(pairs);
}

Pairs motion_reference(const Lines& current,
                       const Lines& previous,
                       const Vec2f& movement,
                       const MotionFilterSpec& spec) {
  lsfm::MotionLineFilter<float, Lines> filter(spec.max_distance, spec.angle_th, spec.width, spec.height);
  LinePairs pairs;
  std::vector<int> current_counts;
  std::vector<int> previous_counts;
  filter.create(current, previous, std::make_pair(movement.x(), movement.y()), pairs, current_counts, previous_counts);
  return sorted(pairs);
}

/// @brief Expect a call to be refused with a message that holds `part`.
template <class Call>
void expect_refused(Call call, const std::string& part) {
  try {
    call();
    ADD_FAILURE() << "nothing thrown, expected: " << part;
  } catch (const std::invalid_argument& e) {
    EXPECT_NE(std::string(e.what()).find(part), std::string::npos) << e.what();
  }
}

TEST(CpuPath, StereoPairsAreThoseOfStereoLineFilter) {
  const TwoViews views = two_views(400, 1, 50.0F);
  for (const StereoFilterSpec& spec : kStereoSpecs) {
    SCOPED_TRACE(text(spec));
    SwitchedStereoLineFilter filter = cpu_stereo(spec);
    const Pairs expected = stereo_reference(views.first, views.second, spec);
    EXPECT_EQ(indices(filter.candidates(views.first, views.second)), expected);
    EXPECT_EQ(filter.backend(), Backend::kCpu);
    EXPECT_FALSE(filter.choice().reason.empty());
    if (spec.max_disparity > 0) {
      EXPECT_GT(expected.size(), 100U);
    }
  }
}

TEST(CpuPath, MotionPairsAreThoseOfMotionLineFilter) {
  const TwoViews views = two_views(400, 2, 20.0F);
  const Vec2f movement(12.5F, 3.25F);
  for (const MotionFilterSpec& spec : kMotionSpecs) {
    SCOPED_TRACE(text(spec));
    SwitchedMotionLineFilter filter = cpu_motion(spec);
    const Pairs expected = motion_reference(views.first, views.second, movement, spec);
    EXPECT_EQ(indices(filter.candidates(views.first, views.second, movement)), expected);
    EXPECT_EQ(filter.backend(), Backend::kCpu);
    if (spec.angle_th > 0) {
      EXPECT_GT(expected.size(), 100U);
    }
  }
}

TEST(CpuPath, TheMovementIsTakenIntoAccount) {
  const Lines previous{line(100.0F, 100.0F, 160.0F, 130.0F)};
  const Lines current = shifted(previous, 300.0F, 200.0F);
  SwitchedMotionLineFilter filter = cpu_motion();
  EXPECT_TRUE(filter.candidates(current, previous, Vec2f(0.0F, 0.0F)).empty());
  EXPECT_EQ(indices(filter.candidates(current, previous, Vec2f(300.0F, 200.0F))), (Pairs{{0, 0}}));
}

TEST(CpuPath, AMotionPairIsKeptAcrossZeroDegrees) {
  // Directions of 1 and 359 degrees, 2 apart.
  const Lines current{line(100.0F, 100.0F, 200.0F, 101.75F)};
  const Lines previous{line(100.0F, 101.75F, 200.0F, 100.0F)};
  EXPECT_EQ(indices(cpu_motion(motion_spec(3.0F)).candidates(current, previous, Vec2f(0.0F, 0.0F))), (Pairs{{0, 0}}));
  EXPECT_TRUE(cpu_motion(motion_spec(1.0F)).candidates(current, previous, Vec2f(0.0F, 0.0F)).empty());
}

TEST(CpuPath, AMotionPairNeedsOneNearEnd) {
  const Vec2f movement(30.0F, 40.0F);
  const Lines previous{line(100.0F, 100.0F, 200.0F, 100.0F)};
  // Exactly 5 pixels from the moved line at both ends, and less at one end of a longer line.
  const Lines current{line(133.0F, 144.0F, 233.0F, 144.0F), line(130.0F, 141.0F, 300.0F, 141.0F)};
  EXPECT_EQ(indices(cpu_motion(motion_spec(5.0F, 5.0F)).candidates(current, previous, movement)),
            (Pairs{{0, 0}, {1, 0}}));
  EXPECT_EQ(indices(cpu_motion(motion_spec(5.0F, 4.5F)).candidates(current, previous, movement)), (Pairs{{1, 0}}));
  EXPECT_TRUE(cpu_motion(motion_spec(5.0F, 0.5F)).candidates(current, previous, movement).empty());
  EXPECT_EQ(cpu_motion(motion_spec(5.0F, 0.0F)).candidates(current, previous, movement).size(), 2U);
}

TEST(CpuPath, ThePairsFeedTheBruteForceMatcher) {
  const Lines left{line(100.0F, 50.0F, 100.0F, 150.0F), line(300.0F, 60.0F, 310.0F, 160.0F)};
  const Lines right = shifted(left, -20.0F, 0.0F);
  SwitchedStereoLineFilter filter = cpu_stereo(stereo_spec(50.0F));
  const LinePairs& pairs = filter.candidates(left, right);
  ASSERT_EQ(indices(pairs), (Pairs{{0, 0}, {1, 1}}));
  EXPECT_EQ(pairs[0].filterState, lsfm::FS_NONE);

  using Descriptor = lsfm::FdMat<float>;
  const auto descriptors = [](float a, float b) {
    return std::vector<Descriptor>{Descriptor(cv::Mat(1, 4, CV_32FC1, cv::Scalar(a))),
                                   Descriptor(cv::Mat(1, 4, CV_32FC1, cv::Scalar(b)))};
  };
  lsfm::FmBruteForce<float, Descriptor> matcher;
  matcher.trainMatches(descriptors(1.0F, 2.0F), descriptors(1.0F, 3.0F), pairs);
  ASSERT_EQ(matcher.graph().distances.size(), 2U);
  EXPECT_EQ(matcher.graph().distances[0].distance, 0.0F);
  EXPECT_EQ(matcher.graph().distances[1].distance, 2.0F);
}

TEST(CpuPath, SpecAndStateBeforeTheFirstCall) {
  const SwitchedStereoLineFilter stereo = cpu_stereo(stereo_spec(7.0F));
  EXPECT_EQ(stereo.spec().max_disparity, 7.0F);
  EXPECT_TRUE(stereo.pairs().empty());
  EXPECT_EQ(stereo.backend(), Backend::kCpu);
  EXPECT_EQ(stereo.choice().reason, "nothing filtered yet");
  const SwitchedMotionLineFilter motion = cpu_motion(motion_spec(3.0F, 7.0F));
  EXPECT_EQ(motion.spec().angle_th, 3.0F);
  EXPECT_EQ(motion.spec().max_distance, 7.0F);
  EXPECT_TRUE(motion.pairs().empty());
  EXPECT_EQ(motion.backend(), Backend::kCpu);
  EXPECT_EQ(motion.choice().reason, "nothing filtered yet");
}

TEST(CpuPath, EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy) {
  const TwoViews views = two_views(40, 3, 0.0F);
  const Vec2f movement(1.0F, 1.0F);
  for (const BackendMode mode : {BackendMode::kCpu, BackendMode::kCuda, BackendMode::kAuto}) {
    SwitchedStereoLineFilter stereo(stereo_spec(), policy_of(mode), context_with(false));
    EXPECT_EQ(indices(stereo.candidates(views.first, views.second)),
              stereo_reference(views.first, views.second, stereo_spec()));
    EXPECT_EQ(stereo.backend(), Backend::kCpu);
    EXPECT_FALSE(stereo.choice().reason.empty());
    SwitchedMotionLineFilter motion(motion_spec(), policy_of(mode), context_with(false));
    EXPECT_EQ(indices(motion.candidates(views.first, views.second, movement)),
              motion_reference(views.first, views.second, movement, motion_spec()));
    EXPECT_EQ(motion.backend(), Backend::kCpu);
  }
}

/// @brief Whether the policy chose CUDA, on machines without a device or a build with CUDA too, where the call falls
/// back.
bool chose_cuda(const lsfm::BackendChoice& choice) {
  return choice.backend == Backend::kCuda || choice.reason == "this build has no CUDA line filter" ||
         choice.reason.rfind("the device failed (", 0) == 0;
}

TEST(CpuPath, TheThresholdCountsThePairs) {
  const TwoViews views = two_views(20, 4, 0.0F);  // 20 lines and 40
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 800;
  SwitchedStereoLineFilter stereo(stereo_spec(), policy, context_with(true));
  SwitchedMotionLineFilter motion(motion_spec(), policy, context_with(true));
  stereo.candidates(views.first, views.second);
  motion.candidates(views.first, views.second, Vec2f(0.0F, 0.0F));
  EXPECT_TRUE(chose_cuda(stereo.choice())) << stereo.choice().reason;
  EXPECT_TRUE(chose_cuda(motion.choice())) << motion.choice().reason;

  const Lines fewer(views.second.begin(), views.second.end() - 1);
  stereo.candidates(views.first, fewer);
  motion.candidates(views.first, fewer, Vec2f(0.0F, 0.0F));
  EXPECT_FALSE(chose_cuda(stereo.choice()));
  EXPECT_FALSE(chose_cuda(motion.choice()));
}

TEST(CpuPath, FewLinesStayOnTheCpuWithoutACalibration) {
  // 90000 and 40000 pairs: below the thresholds of 250000 and 62500, the first above the library's 76800.
  const Lines lines = random_lines(300, 12, 0.0F);
  const Lines fewer = random_lines(200, 12, 0.0F);
  SwitchedStereoLineFilter stereo(stereo_spec(), policy_of(BackendMode::kAuto), context_with(true));
  SwitchedMotionLineFilter motion(motion_spec(), policy_of(BackendMode::kAuto), context_with(true));
  stereo.candidates(lines, lines);
  motion.candidates(fewer, fewer, Vec2f(0.0F, 0.0F));
  EXPECT_FALSE(chose_cuda(stereo.choice())) << stereo.choice().reason;
  EXPECT_FALSE(chose_cuda(motion.choice())) << motion.choice().reason;
}

TEST(CpuPath, TheCalibrationOfTheOperationDecides) {
  EXPECT_EQ(lsfm::stereo_filter_operation(), "filter.stereo");
  EXPECT_EQ(lsfm::motion_filter_operation(), "filter.motion");
  const TwoViews views = two_views(20, 5, 0.0F);  // 800 pairs
  for (const bool stereo_on_gpu : {true, false}) {
    // One operation is faster on the GPU at every size, the other never.
    lsfm::Calibration calibration;
    calibration.set_samples("filter.stereo", {{100, 1.0, stereo_on_gpu ? 0.5 : 2.0}});
    calibration.set_samples("filter.motion", {{100, 1.0, stereo_on_gpu ? 2.0 : 0.5}});
    BackendContext context = context_with(true);
    context.calibration = &calibration;
    SwitchedStereoLineFilter stereo(stereo_spec(), policy_of(BackendMode::kAuto), context);
    SwitchedMotionLineFilter motion(motion_spec(), policy_of(BackendMode::kAuto), context);
    stereo.candidates(views.first, views.second);
    motion.candidates(views.first, views.second, Vec2f(0.0F, 0.0F));
    EXPECT_EQ(chose_cuda(stereo.choice()), stereo_on_gpu) << stereo.choice().reason;
    EXPECT_EQ(chose_cuda(motion.choice()), !stereo_on_gpu) << motion.choice().reason;
  }
}

TEST(CpuPath, NoPairRunsOnTheCpuInEveryMode) {
  const Lines lines = random_lines(5, 6, 0.0F);
  for (const BackendMode mode : {BackendMode::kCpu, BackendMode::kCuda, BackendMode::kAuto}) {
    SwitchedStereoLineFilter stereo(stereo_spec(), policy_of(mode), context_with(true));
    SwitchedMotionLineFilter motion(motion_spec(), policy_of(mode), context_with(true));
    for (const auto& [first, second] : {std::make_pair(lines, Lines()), std::make_pair(Lines(), lines)}) {
      EXPECT_TRUE(stereo.candidates(first, second).empty());
      EXPECT_TRUE(motion.candidates(first, second, Vec2f(0.0F, 0.0F)).empty());
      EXPECT_EQ(stereo.backend(), Backend::kCpu);
      EXPECT_EQ(motion.backend(), Backend::kCpu);
      EXPECT_EQ(stereo.choice().reason, "there is no pair of lines");
      EXPECT_EQ(motion.choice().reason, "there is no pair of lines");
    }
  }
}

TEST(CpuPath, BadSpecIsRefused) {
  StereoFilterSpec no_height = stereo_spec();
  no_height.height = 0;
  for (const auto& [spec, part] :
       std::vector<std::pair<StereoFilterSpec, std::string>>{{no_height, "height"},
                                                             {stereo_spec(-1.0F), "max_disparity"},
                                                             {stereo_spec(kInfinity), "max_disparity"},
                                                             {stereo_spec(kNaN), "max_disparity"},
                                                             {stereo_spec(1.0F, 0.0F), "angle_th"},
                                                             {stereo_spec(1.0F, kNaN), "angle_th"},
                                                             {stereo_spec(1.0F, 1.0F, 0.0F), "min_y_overlap"},
                                                             {stereo_spec(1.0F, 1.0F, 1.01F), "min_y_overlap"},
                                                             {stereo_spec(1.0F, 1.0F, kNaN), "min_y_overlap"}}) {
    expect_refused([&s = spec] { cpu_stereo(s); }, part);
  }
  MotionFilterSpec no_width = motion_spec();
  no_width.width = 0;
  MotionFilterSpec negative_height = motion_spec();
  negative_height.height = -1;
  for (const auto& [spec, part] :
       std::vector<std::pair<MotionFilterSpec, std::string>>{{no_width, "image size"},
                                                             {negative_height, "image size"},
                                                             {motion_spec(-1.0F), "angle_th"},
                                                             {motion_spec(kNaN), "angle_th"},
                                                             {motion_spec(1.0F, -1.0F), "max_distance"},
                                                             {motion_spec(1.0F, kInfinity), "max_distance"},
                                                             {motion_spec(1.0F, kNaN), "max_distance"}}) {
    expect_refused([&s = spec] { cpu_motion(s); }, part);
  }
}

TEST(CpuPath, BadLinesAreRefusedByName) {
  const LineSegment2f good = line(10.0F, 10.0F, 60.0F, 40.0F);
  SwitchedStereoLineFilter stereo = cpu_stereo();
  SwitchedMotionLineFilter motion = cpu_motion();
  const Vec2f still(0.0F, 0.0F);
  for (const LineSegment2f& bad :
       {line(kNaN, 1.0F, 5.0F, 5.0F), line(1.0F, kInfinity, 5.0F, 5.0F), line(0.0F, 0.0F, 1.5F * kLimit, 0.0F)}) {
    const Lines good_lines{good};
    const Lines bad_lines{good, bad};
    expect_refused([&] { stereo.candidates(bad_lines, good_lines); }, "(left image) got line 1");
    expect_refused([&] { stereo.candidates(good_lines, bad_lines); }, "(right image) got line 1");
    expect_refused([&] { motion.candidates(bad_lines, good_lines, still); }, "(new frame) got line 1");
    expect_refused([&] { motion.candidates(good_lines, bad_lines, still); }, "(previous frame) got line 1");
  }
  expect_refused([&] { motion.candidates({good}, {good}, Vec2f(kNaN, 0.0F)); }, "finite movement");
  expect_refused([&] { motion.candidates({good}, {good}, Vec2f(0.0F, 2.0F * kLimit)); }, "moved) got line 0");
}

/// @brief Lines inside, at the border and far outside the image, some of which stopped earlier motion filters.
const Lines kLinesAnywhere{
    line(10.0F, 10.0F, 60.0F, 40.0F),       line(600.0F, 400.0F, 690.0F, 420.0F),
    line(500.0F, 300.0F, 640.0F, 20.0F),    line(-30.0F, 100.0F, -20.0F, 200.0F),
    line(0.0F, 0.0F, 219000.0F, 160000.0F), line(572493.875F, 613775.062F, 11182.5566F, 613920.562F),
    line(-9000.0F, 240.0F, 9000.0F, 241.0F)};

TEST(CpuPath, LinesOutsideTheImageHaveThePairsOfMotionLineFilter) {
  SwitchedMotionLineFilter filter = cpu_motion(motion_spec(30.0F, 0.0F));
  for (const Vec2f& movement : {Vec2f(0.0F, 0.0F), Vec2f(9.0F, 104.0F), Vec2f(-5000.0F, -5000.0F)}) {
    SCOPED_TRACE(movement.x());
    EXPECT_EQ(indices(filter.candidates(kLinesAnywhere, kLinesAnywhere, movement)),
              motion_reference(kLinesAnywhere, kLinesAnywhere, movement, filter.spec()));
  }
}

TEST(CpuPath, AMovedLineMoreThanACellOutsideHasNoPair) {
  // A cell is 53.3 pixels wide. The line starts at x 600 and is moved to 690 and to 700, on both sides of 693.3.
  const Lines previous{line(600.0F, 400.0F, 620.0F, 400.0F)};
  const Lines current{line(630.0F, 400.0F, 639.0F, 400.0F)};
  SwitchedMotionLineFilter filter = cpu_motion();
  EXPECT_EQ(indices(filter.candidates(current, previous, Vec2f(90.0F, 0.0F))), (Pairs{{0, 0}}));
  EXPECT_TRUE(filter.candidates(current, previous, Vec2f(100.0F, 0.0F)).empty());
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

void expect_device_equals_cpu(SwitchedStereoLineFilter& device, const TwoViews& views) {
  SwitchedStereoLineFilter host = cpu_stereo(device.spec());
  const Pairs actual = indices(device.candidates(views.first, views.second));
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  EXPECT_EQ(actual, indices(host.candidates(views.first, views.second)));
}

void expect_device_equals_cpu(SwitchedMotionLineFilter& device, const TwoViews& views, const Vec2f& movement) {
  SwitchedMotionLineFilter host = cpu_motion(device.spec());
  const Pairs actual = indices(device.candidates(views.first, views.second, movement));
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  EXPECT_EQ(actual, indices(host.candidates(views.first, views.second, movement)));
}

TEST(DevicePath, StereoDeviceMatchesCpu) {
  if (!have_device()) return;
  for (const StereoFilterSpec& spec : kStereoSpecs) {
    SCOPED_TRACE(text(spec));
    SwitchedStereoLineFilter device(spec, policy_of(BackendMode::kCuda));
    // One filter for changing numbers of lines.
    for (const int count : {2000, 1, 65, 300}) expect_device_equals_cpu(device, two_views(count, 7, 50.0F));
  }
}

TEST(DevicePath, MotionDeviceMatchesCpu) {
  if (!have_device()) return;
  for (const MotionFilterSpec& spec : kMotionSpecs) {
    SCOPED_TRACE(text(spec));
    SwitchedMotionLineFilter device(spec, policy_of(BackendMode::kCuda));
    for (const int count : {2000, 1, 65, 300}) {
      expect_device_equals_cpu(device, two_views(count, 8, 20.0F), Vec2f(12.5F, 3.25F));
    }
  }
}

TEST(DevicePath, LinesOutsideTheImageHaveThePairsOfTheCpu) {
  if (!have_device()) return;
  SwitchedMotionLineFilter device(motion_spec(30.0F, 0.0F), policy_of(BackendMode::kCuda));
  for (const Vec2f& movement : {Vec2f(0.0F, 0.0F), Vec2f(9.0F, 104.0F), Vec2f(-5000.0F, -5000.0F)}) {
    SCOPED_TRACE(movement.x());
    expect_device_equals_cpu(device, {kLinesAnywhere, kLinesAnywhere}, movement);
    expect_device_equals_cpu(device, two_views(500, 12, 400.0F), movement);
  }
}

TEST(DevicePath, NoKeptPairGivesAnEmptyList) {
  if (!have_device()) return;
  SwitchedStereoLineFilter device(stereo_spec(), policy_of(BackendMode::kCuda));
  // The right line lies to the right of the left one.
  EXPECT_TRUE(device.candidates({line(10.0F, 10.0F, 10.0F, 90.0F)}, {line(20.0F, 10.0F, 20.0F, 90.0F)}).empty());
  EXPECT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
}

TEST(DevicePath, PairsBeyondOneLaunchAreTested) {
  if (!have_device()) return;
  // A launch tests 2^25 pairs, those of 1664 lines with 20000.
  TwoViews views = two_views(10000, 9, 50.0F);
  const Lines more = random_lines(5000, 10, 50.0F);
  views.first.insert(views.first.end(), more.begin(), more.end());
  SwitchedStereoLineFilter device(stereo_spec(20.0F, 2.0F), policy_of(BackendMode::kCuda));
  expect_device_equals_cpu(device, views);
}

TEST(DevicePath, ADeviceErrorRunsOnTheCpuAndSaysSo) {
  const TwoViews views = two_views(50, 11, 0.0F);
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;  // No machine has this many devices, so using it fails.
  SwitchedStereoLineFilter stereo(stereo_spec(), policy, context_with(true));
  SwitchedMotionLineFilter motion(motion_spec(), policy, context_with(true));
  // Twice: the failure leaves no state behind that the next call would trip over.
  for (int call = 0; call != 2; ++call) {
    EXPECT_EQ(indices(stereo.candidates(views.first, views.second)),
              stereo_reference(views.first, views.second, stereo_spec()));
    EXPECT_EQ(indices(motion.candidates(views.first, views.second, Vec2f(0.0F, 0.0F))),
              motion_reference(views.first, views.second, Vec2f(0.0F, 0.0F), motion_spec()));
    for (const lsfm::BackendChoice& choice : {stereo.choice(), motion.choice()}) {
      EXPECT_EQ(choice.backend, Backend::kCpu);
      EXPECT_EQ(choice.reason.rfind("the device failed (", 0), 0U) << choice.reason;
      EXPECT_NE(choice.reason.find("); ran on the CPU"), std::string::npos) << choice.reason;
    }
  }
}

#endif

}  // namespace
