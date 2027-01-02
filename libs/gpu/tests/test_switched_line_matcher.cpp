//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_switched_line_matcher.cpp
/// @brief Tests of the stereo and the motion line matcher that follow the backend policy

#include <geometry/line.hpp>
#include <gpu/calibration.hpp>
#include <gpu/detail/line_matches.hpp>
#include <gpu/environment.hpp>
#include <gpu/line_matcher.hpp>
#include <gpu/lr_descriptor.hpp>
#include <lfd/LRDescriptor.hpp>
#include <lfd/MotionLineMatcher.hpp>
#include <lfd/StereoLineMatcher.hpp>
#include <opencv2/imgproc/imgproc.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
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
using lsfm::LineImages;
using lsfm::LineMatches;
using lsfm::LineSegment2f;
using lsfm::MotionMatcherSpec;
using lsfm::StereoMatcherSpec;
using lsfm::SwitchedMotionLineMatcher;
using lsfm::SwitchedStereoLineMatcher;
using lsfm::Vec2f;
using Lines = std::vector<LineSegment2f>;
using Pairs = std::vector<std::pair<int, int>>;

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

constexpr int kWidth = 640;
constexpr int kHeight = 480;
constexpr int kDisparity = 12;

LineSegment2f line(float x1, float y1, float x2, float y2) { return LineSegment2f(lsfm::Vec4f(x1, y1, x2, y2)); }

/// @brief Random lines of any direction inside the image.
Lines random_lines(int count, std::uint64_t seed) {
  cv::RNG rng(seed);
  Lines lines;
  while (static_cast<int>(lines.size()) != count) {
    const float x = rng.uniform(30.0F, static_cast<float>(kWidth) - 30.0F);
    const float y = rng.uniform(10.0F, static_cast<float>(kHeight) - 10.0F);
    const float length = rng.uniform(5.0F, 120.0F);
    const float angle = rng.uniform(0.0F, 6.2831853F);
    const float x2 = x + length * std::cos(angle);
    const float y2 = y + length * std::sin(angle);
    if (x2 > 30.0F && y2 > 10.0F && x2 < static_cast<float>(kWidth) - 30.0F &&
        y2 < static_cast<float>(kHeight) - 10.0F) {
      lines.push_back(line(x, y, x2, y2));
    }
  }
  return lines;
}

/// @brief One view of a scene.
struct View {
  LineImages images{};
  Lines lines{};
};

/// @brief Two views of a textured scene. The second shows it `kDisparity` pixels further left, with noise of its own.
struct TwoViews {
  View first{};
  View second{};
};

LineImages images_of(const cv::Mat& img, bool integers) {
  LineImages images;
  img.convertTo(images.img, integers ? CV_8U : CV_32F);
  const int depth = integers ? CV_16S : CV_32F;
  cv::Sobel(images.img, images.gx, depth, 1, 0);
  cv::Sobel(images.img, images.gy, depth, 0, 1);
  return images;
}

/// @brief Views with `count` lines each has in common, in a different order, and half as many of their own.
TwoViews two_views(int count, std::uint64_t seed, bool integers = true) {
  cv::RNG rng(seed);
  cv::Mat scene(kHeight, kWidth + kDisparity, CV_8UC1);
  rng.fill(scene, cv::RNG::UNIFORM, 0, 256);
  cv::GaussianBlur(scene, scene, cv::Size(0, 0), 2.0);
  cv::normalize(scene, scene, 10, 240, cv::NORM_MINMAX);
  cv::Mat noise(scene.size(), CV_8UC1);
  rng.fill(noise, cv::RNG::UNIFORM, 0, 8);
  const cv::Mat noisy = scene + noise;

  TwoViews views;
  views.first.images = images_of(scene(cv::Rect(0, 0, kWidth, kHeight)), integers);
  views.second.images = images_of(noisy(cv::Rect(kDisparity, 0, kWidth, kHeight)), integers);
  views.first.lines = random_lines(count + count / 2, seed + 1);
  for (int i = count; i-- != 0;) {
    const LineSegment2f& l = views.first.lines[static_cast<std::size_t>(i)];
    const auto shift = static_cast<float>(kDisparity);
    views.second.lines.push_back(
        line(getX(l.startPoint()) - shift, getY(l.startPoint()), getX(l.endPoint()) - shift, getY(l.endPoint())));
  }
  const Lines others = random_lines(count / 2, seed + 2);
  views.second.lines.insert(views.second.lines.end(), others.begin(), others.end());
  return views;
}

/// @brief The movement from the second view to the first.
Vec2f movement() { return {static_cast<float>(kDisparity), 0.0F}; }

StereoMatcherSpec stereo_spec(float max_disparity = 10000.0F, float angle_th = 5.0F, float max_distance = 0.0F) {
  StereoMatcherSpec spec;
  spec.filter.height = kHeight;
  spec.filter.max_disparity = max_disparity;
  spec.filter.angle_th = angle_th;
  spec.max_distance = max_distance;
  return spec;
}

MotionMatcherSpec motion_spec(float angle_th = 5.0F, float max_distance = 1000.0F) {
  MotionMatcherSpec spec;
  spec.filter.width = kWidth;
  spec.filter.height = kHeight;
  spec.filter.angle_th = angle_th;
  spec.filter.max_distance = max_distance;
  return spec;
}

template <class Spec>
Spec with_rows_at(Spec spec, float pos, float step_dir, float lstep) {
  spec.descriptor.pos = pos;
  spec.descriptor.step_dir = step_dir;
  spec.descriptor.lstep = lstep;
  return spec;
}

/// @brief The defaults, a small disparity, a wide angle, a limit of the distance, and rows elsewhere.
const std::vector<StereoMatcherSpec> kStereoSpecs{stereo_spec(), stereo_spec(40.0F), stereo_spec(200.0F, 45.0F),
                                                  stereo_spec(10000.0F, 5.0F, 2000.0F),
                                                  with_rows_at(stereo_spec(), 2.0F, 1.0F, 1.5F)};

/// @brief The defaults, a wide angle, a small distance and no limit of it, and rows elsewhere.
const std::vector<MotionMatcherSpec> kMotionSpecs{motion_spec(), motion_spec(29.0F), motion_spec(5.0F, 25.0F),
                                                  motion_spec(29.0F, 0.0F),
                                                  with_rows_at(motion_spec(), -2.0F, -1.0F, 0.7F)};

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

SwitchedStereoLineMatcher cpu_stereo(const StereoMatcherSpec& spec = stereo_spec()) {
  return {spec, policy_of(BackendMode::kCpu), context_with(false)};
}

SwitchedMotionLineMatcher cpu_motion(const MotionMatcherSpec& spec = motion_spec()) {
  return {spec, policy_of(BackendMode::kCpu), context_with(false)};
}

const LineMatches& match(SwitchedStereoLineMatcher& matcher, const TwoViews& views) {
  return matcher.match(views.first.images, views.first.lines, views.second.images, views.second.lines);
}

const LineMatches& match(SwitchedMotionLineMatcher& matcher, const TwoViews& views) {
  return matcher.match(views.first.images, views.first.lines, views.second.images, views.second.lines, movement());
}

/// @brief The descriptors of a view, which a switched descriptor computes on the CPU.
cv::Mat describe(const View& view, const lsfm::LrSpec& spec) {
  lsfm::SwitchedLrDescriptor lr(spec, policy_of(BackendMode::kCpu), context_with(false));
  return lr.describe(view.images.gx, view.images.gy, view.images.img, view.lines);
}

const LineMatches& match_descriptors(SwitchedStereoLineMatcher& matcher, const TwoViews& views) {
  return matcher.match_descriptors(describe(views.first, matcher.spec().descriptor), views.first.lines,
                                   describe(views.second, matcher.spec().descriptor), views.second.lines);
}

const LineMatches& match_descriptors(SwitchedMotionLineMatcher& matcher, const TwoViews& views) {
  return matcher.match_descriptors(describe(views.first, matcher.spec().descriptor), views.first.lines,
                                   describe(views.second, matcher.spec().descriptor), views.second.lines, movement());
}

template <class G, class I>
using Helper = lsfm::GchGradImgInterpolate<float,
                                           3,
                                           2,
                                           lsfm::RotationAlign<float>,
                                           lsfm::FastRoundNearestInterpolator<float, G>,
                                           lsfm::FastRoundNearestInterpolator<float, I>>;

template <class G, class I>
using Creator = lsfm::FdcGenericLR<float, LineSegment2f, Helper<G, I>>;

template <class G, class I>
Creator<G, I> creator_of(const LineImages& images, const lsfm::LrSpec& spec) {
  return {{{"gx", images.gx}, {"gy", images.gy}, {"img", images.img}}, spec.pos, spec.step_dir, spec.lstep};
}

template <class G, class I>
LineMatches reference_as(const TwoViews& views, const StereoMatcherSpec& spec) {
  Creator<G, I> left = creator_of<G, I>(views.first.images, spec.descriptor);
  Creator<G, I> right = creator_of<G, I>(views.second.images, spec.descriptor);
  lsfm::StereoLineMatcher<float, Lines, Helper<G, I>> matcher(left, right, spec.filter.height,
                                                              spec.filter.max_disparity, spec.filter.angle_th,
                                                              spec.filter.min_y_overlap, spec.max_distance);
  LineMatches matches;
  matcher.match(views.first.lines, views.second.lines, matches);
  return matches;
}

template <class G, class I>
LineMatches reference_as(const TwoViews& views, const MotionMatcherSpec& spec) {
  Creator<G, I> current = creator_of<G, I>(views.first.images, spec.descriptor);
  Creator<G, I> previous = creator_of<G, I>(views.second.images, spec.descriptor);
  lsfm::MotionLineMatcher<float, Lines, Creator<G, I>> matcher(current, previous, spec.filter.width, spec.filter.height,
                                                               spec.filter.angle_th, spec.filter.max_distance);
  LineMatches matches;
  matcher.match(views.first.lines, views.second.lines, std::make_pair(getX(movement()), getY(movement())), matches);
  return matches;
}

/// @brief What the matcher of `lib_lfd` gives, sorted by the first line.
template <class Spec>
LineMatches reference(const TwoViews& views, const Spec& spec) {
  LineMatches matches = views.first.images.gx.type() == CV_16SC1 ? reference_as<short, uchar>(views, spec)
                                                                 : reference_as<float, float>(views, spec);
  std::sort(matches.begin(), matches.end(), [](const auto& a, const auto& b) { return a.queryIdx < b.queryIdx; });
  return matches;
}

Pairs indices(const LineMatches& matches) {
  Pairs pairs;
  for (const auto& m : matches) pairs.emplace_back(m.queryIdx, m.matchIdx);
  return pairs;
}

std::vector<float> distances(const LineMatches& matches) {
  std::vector<float> values;
  for (const auto& m : matches) values.push_back(m.distance);
  return values;
}

/// @brief Expect the matches of `lib_lfd`: OpenCV adds up its distances in another order.
void expect_matches(const LineMatches& actual, const LineMatches& expected) {
  ASSERT_EQ(indices(actual), indices(expected));
  for (std::size_t i = 0; i != actual.size(); ++i) {
    EXPECT_FLOAT_EQ(actual[i].distance, expected[i].distance) << "match " << i;
  }
}

/// @brief Expect the same matches with the same distances. With fast-math, as `--config=release` builds, a descriptor
/// sample right between two pixels can be read from either on the CPU and on the device, so a few distances differ:
/// at most two, or one in twenty, by no more than a quarter.
void expect_same(const LineMatches& actual, const LineMatches& expected) {
  EXPECT_EQ(indices(actual), indices(expected));
#if defined(LSFM_FAST_MATH)
  ASSERT_EQ(actual.size(), expected.size());
  std::size_t off = 0;
  for (std::size_t i = 0; i != actual.size(); ++i) {
    const float e = expected[i].distance;
    const float scale = std::max(1.0F, std::abs(e));
    EXPECT_NEAR(actual[i].distance, e, 0.25F * scale) << "match " << i;
    if (std::abs(actual[i].distance - e) > 1e-5F * scale) ++off;
  }
  EXPECT_LE(off, std::max<std::size_t>(2, actual.size() / 20)) << "of " << actual.size() << " matches";
#else
  EXPECT_EQ(distances(actual), distances(expected));
#endif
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

/// @brief Whether the policy chose CUDA, on machines without a device or a build with CUDA too, where the call falls
/// back.
bool chose_cuda(const lsfm::BackendChoice& choice) {
  return choice.backend == Backend::kCuda || choice.reason == "this build has no CUDA line matcher" ||
         choice.reason.rfind("the device failed (", 0) == 0;
}

TEST(CpuPath, StereoMatchesAreThoseOfStereoLineMatcher) {
  for (const bool integers : {true, false}) {
    const TwoViews views = two_views(300, 1, integers);
    for (std::size_t i = 0; i != kStereoSpecs.size(); ++i) {
      SCOPED_TRACE("spec " + std::to_string(i) + (integers ? ", integers" : ", floats"));
      SwitchedStereoLineMatcher matcher = cpu_stereo(kStereoSpecs[i]);
      expect_matches(match(matcher, views), reference(views, kStereoSpecs[i]));
      EXPECT_GT(matcher.matches().size(), 150U);
      EXPECT_EQ(matcher.backend(), Backend::kCpu);
      EXPECT_FALSE(matcher.choice().reason.empty());
    }
  }
}

TEST(CpuPath, MotionMatchesAreThoseOfMotionLineMatcher) {
  for (const bool integers : {true, false}) {
    const TwoViews views = two_views(300, 2, integers);
    for (std::size_t i = 0; i != kMotionSpecs.size(); ++i) {
      SCOPED_TRACE("spec " + std::to_string(i) + (integers ? ", integers" : ", floats"));
      SwitchedMotionLineMatcher matcher = cpu_motion(kMotionSpecs[i]);
      expect_matches(match(matcher, views), reference(views, kMotionSpecs[i]));
      EXPECT_GT(matcher.matches().size(), 150U);
      EXPECT_EQ(matcher.backend(), Backend::kCpu);
    }
  }
}

TEST(CpuPath, TheLimitsLeaveMatchesOut) {
  const TwoViews views = two_views(300, 3);
  SwitchedStereoLineMatcher open = cpu_stereo();
  const LineMatches all = match(open, views);
  const std::vector<float> all_distances = distances(all);
  const float limit = all_distances[all_distances.size() / 2];
  SwitchedStereoLineMatcher limited = cpu_stereo(stereo_spec(10000.0F, 5.0F, limit));
  LineMatches expected;
  std::copy_if(all.begin(), all.end(), std::back_inserter(expected),
               [&](const auto& m) { return m.distance <= limit; });
  EXPECT_LT(expected.size(), all.size());
  expect_same(match(limited, views), expected);
}

TEST(CpuPath, MatchedLinesAreTheMovedOnes) {
  constexpr int kCount = 200;
  const TwoViews views = two_views(kCount, 4);
  SwitchedStereoLineMatcher stereo = cpu_stereo();
  SwitchedMotionLineMatcher motion = cpu_motion();
  for (const LineMatches& matches : {match(stereo, views), match(motion, views)}) {
    const auto right = std::count_if(matches.begin(), matches.end(), [](const auto& m) {
      return m.queryIdx < kCount && m.matchIdx == kCount - 1 - m.queryIdx;
    });
    EXPECT_GT(right, kCount * 8 / 10);
  }
}

TEST(CpuPath, GivenDescriptorsGiveTheSameMatches) {
  const TwoViews views = two_views(150, 5);
  for (const StereoMatcherSpec& spec : kStereoSpecs) {
    SwitchedStereoLineMatcher matcher = cpu_stereo(spec);
    const LineMatches from_images = match(matcher, views);
    expect_same(match_descriptors(matcher, views), from_images);
  }
  for (const MotionMatcherSpec& spec : kMotionSpecs) {
    SwitchedMotionLineMatcher matcher = cpu_motion(spec);
    const LineMatches from_images = match(matcher, views);
    expect_same(match_descriptors(matcher, views), from_images);
  }
}

/// @brief Views whose sides differ in the type and the size of their images.
TwoViews mixed_views(int count, std::uint64_t seed) {
  TwoViews views = two_views(count, seed, true);
  const LineImages of_floats = two_views(count, seed, false).second.images;
  const cv::Range rows(0, kHeight - 40);
  views.second.images = {of_floats.gx.rowRange(rows).clone(), of_floats.gy.rowRange(rows).clone(),
                         of_floats.img.rowRange(rows).clone()};
  return views;
}

TEST(CpuPath, TheSidesMayDifferInTypeAndSize) {
  const TwoViews views = mixed_views(100, 17);
  SwitchedStereoLineMatcher stereo = cpu_stereo();
  SwitchedMotionLineMatcher motion = cpu_motion();
  const LineMatches from_stereo = match(stereo, views);
  const LineMatches from_motion = match(motion, views);
  EXPECT_GT(from_stereo.size(), 50U);
  EXPECT_GT(from_motion.size(), 50U);
  // The descriptors are made one side after the other here.
  expect_same(match_descriptors(stereo, views), from_stereo);
  expect_same(match_descriptors(motion, views), from_motion);
}

/// @brief A step along the lines that is longer than line 0 of `short_line_views`.
StereoMatcherSpec long_step_spec() { return with_rows_at(stereo_spec(), -1.0F, 1.0F, 5.0F); }

/// @brief Views whose line 0 is too short for a sample, on both sides, at the place of line 1.
TwoViews short_line_views() {
  TwoViews views = two_views(1, 18);
  views.first.lines = {line(200.0F, 100.0F, 200.0F, 103.0F), line(200.0F, 90.0F, 200.0F, 130.0F)};
  const auto x = static_cast<float>(200 - kDisparity);
  views.second.lines = {line(x, 100.0F, x, 103.0F), line(x, 90.0F, x, 130.0F)};
  return views;
}

TEST(CpuPath, ALineWithoutASampleHasNoMatch) {
  const TwoViews views = short_line_views();
  SwitchedStereoLineMatcher matcher = cpu_stereo(long_step_spec());
  EXPECT_EQ(indices(match(matcher, views)), (Pairs{{1, 1}}));
  SwitchedStereoLineMatcher finer = cpu_stereo();
  EXPECT_EQ(indices(match(finer, views)), (Pairs{{0, 0}, {1, 1}}));
}

/// @brief Three equal lines per side for a stereo matcher, or a motion matcher without a movement.
Lines equal_lines(float x) { return {3, line(x, 100.0F, x, 200.0F)}; }

/// @brief Descriptors with one value each, the first of both sides.
cv::Mat descriptors(const std::vector<float>& values) {
  cv::Mat m = cv::Mat::zeros(static_cast<int>(values.size()), lsfm::SwitchedLrDescriptor::kValues, CV_32FC1);
  for (int i = 0; i != m.rows; ++i) {
    m.at<float>(i, 0) = values[static_cast<std::size_t>(i)];
    m.at<float>(i, lsfm::detail::kLrSideValues) = values[static_cast<std::size_t>(i)];
  }
  return m;
}

/// @brief The cases that fix which candidate wins, for the CPU and for a device.
void check_ranking(SwitchedStereoLineMatcher& stereo, SwitchedMotionLineMatcher& motion) {
  const Lines left = equal_lines(100.0F);
  const Lines right = equal_lines(90.0F);
  // Candidates 1 and 2 are equally near to line 0, and lines 1 and 2 to candidate 0.
  const LineMatches& ties = stereo.match_descriptors(descriptors({1, 5, 5}), left, descriptors({4, 2, 2}), right);
  EXPECT_EQ(indices(ties), (Pairs{{0, 1}, {1, 0}}));
  EXPECT_EQ(distances(ties), (std::vector<float>{1.0F, 1.0F}));

  // A distance that is not a number is no candidate, and an infinite one is the last.
  constexpr float kHuge = 3e38F;
  const LineMatches& odd =
      stereo.match_descriptors(descriptors({kNaN, 1, -kHuge}), left, descriptors({kNaN, kHuge, 3}), right);
  EXPECT_EQ(indices(odd), (Pairs{{1, 2}}));
  EXPECT_EQ(distances(odd), (std::vector<float>{4.0F}));

  // The previous lines are 1, 0 and 5 * 5 from their nearest: more than the mean leaves the last out.
  const LineMatches& mean = motion.match_descriptors(descriptors({1, 10, 25}), left, descriptors({2, 10, 30}),
                                                     equal_lines(100.0F), Vec2f(0.0F, 0.0F));
  EXPECT_EQ(indices(mean), (Pairs{{0, 0}, {1, 1}}));
  EXPECT_EQ(distances(mean), (std::vector<float>{1.0F, 0.0F}));
}

TEST(CpuPath, TheRankingOfCandidates) {
  SwitchedStereoLineMatcher stereo = cpu_stereo();
  SwitchedMotionLineMatcher motion = cpu_motion();
  check_ranking(stereo, motion);
}

TEST(CpuPath, KeysKeepTheOrderOfDistanceThenIndex) {
  using lsfm::detail::candidate_key;
  const std::vector<std::pair<float, int>> ordered{
      {0.0F, 0}, {0.0F, 7}, {1e-40F, 0}, {1.0F, 2147483647}, {1.5F, 1}, {std::numeric_limits<float>::infinity(), 3}};
  for (std::size_t i = 0; i != ordered.size(); ++i) {
    const auto key = candidate_key(ordered[i].first, ordered[i].second);
    EXPECT_EQ(lsfm::detail::key_distance(key), ordered[i].first);
    EXPECT_EQ(lsfm::detail::key_index(key), ordered[i].second);
    EXPECT_LT(key, i + 1 == ordered.size() ? lsfm::detail::kNoCandidate
                                           : candidate_key(ordered[i + 1].first, ordered[i + 1].second));
  }
  EXPECT_FALSE(lsfm::detail::is_ranked(kNaN));
}

TEST(CpuPath, SpecAndStateBeforeTheFirstCall) {
  const SwitchedStereoLineMatcher stereo = cpu_stereo(stereo_spec(7.0F, 3.0F, 2.0F));
  EXPECT_EQ(stereo.spec().filter.max_disparity, 7.0F);
  EXPECT_EQ(stereo.spec().max_distance, 2.0F);
  EXPECT_TRUE(stereo.matches().empty());
  EXPECT_EQ(stereo.backend(), Backend::kCpu);
  EXPECT_EQ(stereo.choice().reason, "nothing matched yet");
  const SwitchedMotionLineMatcher motion = cpu_motion(motion_spec(3.0F, 7.0F));
  EXPECT_EQ(motion.spec().filter.max_distance, 7.0F);
  EXPECT_TRUE(motion.matches().empty());
  EXPECT_EQ(motion.backend(), Backend::kCpu);
  EXPECT_EQ(motion.choice().reason, "nothing matched yet");
}

TEST(CpuPath, EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy) {
  const TwoViews views = two_views(40, 6);
  for (const BackendMode mode : {BackendMode::kCpu, BackendMode::kCuda, BackendMode::kAuto}) {
    SwitchedStereoLineMatcher stereo(stereo_spec(), policy_of(mode), context_with(false));
    SwitchedMotionLineMatcher motion(motion_spec(), policy_of(mode), context_with(false));
    expect_matches(match(stereo, views), reference(views, stereo_spec()));
    expect_matches(match(motion, views), reference(views, motion_spec()));
    EXPECT_EQ(stereo.backend(), Backend::kCpu);
    EXPECT_EQ(motion.backend(), Backend::kCpu);
    EXPECT_FALSE(stereo.choice().reason.empty());
    EXPECT_FALSE(motion.choice().reason.empty());
  }
}

TEST(CpuPath, AFailingDeviceLeavesTheCpusMatches) {
  if (lsfm::cuda_available(99)) GTEST_SKIP() << "a machine with 100 devices";
  const TwoViews views = two_views(40, 7);
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 99;
  SwitchedStereoLineMatcher stereo(stereo_spec(), policy, context_with(true));
  SwitchedMotionLineMatcher motion(motion_spec(), policy, context_with(true));
  expect_matches(match(stereo, views), reference(views, stereo_spec()));
  expect_matches(match(motion, views), reference(views, motion_spec()));
  EXPECT_EQ(stereo.backend(), Backend::kCpu);
  EXPECT_EQ(motion.backend(), Backend::kCpu);
  EXPECT_TRUE(chose_cuda(stereo.choice())) << stereo.choice().reason;
  EXPECT_TRUE(chose_cuda(motion.choice())) << motion.choice().reason;
}

TEST(CpuPath, TheThresholdCountsThePairs) {
  TwoViews views = two_views(20, 8);  // 30 lines per side
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 900;
  SwitchedStereoLineMatcher stereo(stereo_spec(), policy, context_with(true));
  SwitchedMotionLineMatcher motion(motion_spec(), policy, context_with(true));
  match(stereo, views);
  match(motion, views);
  EXPECT_TRUE(chose_cuda(stereo.choice())) << stereo.choice().reason;
  EXPECT_TRUE(chose_cuda(motion.choice())) << motion.choice().reason;
  views.second.lines.pop_back();
  match(stereo, views);
  match(motion, views);
  EXPECT_FALSE(chose_cuda(stereo.choice())) << stereo.choice().reason;
  EXPECT_FALSE(chose_cuda(motion.choice())) << motion.choice().reason;
}

TEST(CpuPath, TheCalibrationOfTheOperationDecides) {
  EXPECT_EQ(lsfm::stereo_matcher_operation(), "match.stereo");
  EXPECT_EQ(lsfm::motion_matcher_operation(), "match.motion");
  const TwoViews views = two_views(20, 9);
  for (const bool stereo_on_gpu : {true, false}) {
    // One operation is faster on the GPU at every size, the other never.
    lsfm::Calibration calibration;
    calibration.set_samples("match.stereo", {{100, 1.0, stereo_on_gpu ? 0.5 : 2.0}});
    calibration.set_samples("match.motion", {{100, 1.0, stereo_on_gpu ? 2.0 : 0.5}});
    BackendContext context = context_with(true);
    context.calibration = &calibration;
    SwitchedStereoLineMatcher stereo(stereo_spec(), policy_of(BackendMode::kAuto), context);
    SwitchedMotionLineMatcher motion(motion_spec(), policy_of(BackendMode::kAuto), context);
    match(stereo, views);
    match(motion, views);
    EXPECT_EQ(chose_cuda(stereo.choice()), stereo_on_gpu) << stereo.choice().reason;
    EXPECT_EQ(chose_cuda(motion.choice()), !stereo_on_gpu) << motion.choice().reason;
  }
}

TEST(CpuPath, NoPairRunsOnTheCpuInEveryMode) {
  const TwoViews views = two_views(4, 10);
  for (const BackendMode mode : {BackendMode::kCpu, BackendMode::kCuda, BackendMode::kAuto}) {
    SwitchedStereoLineMatcher stereo(stereo_spec(), policy_of(mode), context_with(true));
    SwitchedMotionLineMatcher motion(motion_spec(), policy_of(mode), context_with(true));
    // A side without a line needs no images and no descriptors.
    for (const TwoViews& half : {TwoViews{views.first, View()}, TwoViews{View(), views.second}}) {
      EXPECT_TRUE(match(stereo, half).empty());
      EXPECT_TRUE(match(motion, half).empty());
      EXPECT_EQ(stereo.backend(), Backend::kCpu);
      EXPECT_EQ(stereo.choice().reason, "there is no pair of lines");
      EXPECT_EQ(motion.choice().reason, "there is no pair of lines");
    }
    EXPECT_TRUE(stereo.match_descriptors(cv::Mat(), {}, cv::Mat(), {}).empty());
  }
}

TEST(CpuPath, BadSpecIsRefused) {
  expect_refused([] { cpu_stereo(stereo_spec(-1.0F)); }, "SwitchedStereoLineMatcher needs a finite max_disparity");
  expect_refused([] { cpu_stereo(stereo_spec(1.0F, 5.0F, -1.0F)); }, "max_distance");
  expect_refused([] { cpu_stereo(stereo_spec(1.0F, 5.0F, kNaN)); }, "max_distance");
  expect_refused([] { cpu_stereo(with_rows_at(stereo_spec(), 1.0F, 1.0F, 0.0F)); }, "lstep above 0");
  expect_refused([] { cpu_stereo(StereoMatcherSpec()); }, "height");
  expect_refused([] { cpu_motion(motion_spec(-1.0F)); }, "SwitchedMotionLineMatcher needs a finite angle_th");
  expect_refused([] { cpu_motion(with_rows_at(motion_spec(), kNaN, 1.0F, 1.0F)); }, "finite pos");
  expect_refused([] { cpu_motion(MotionMatcherSpec()); }, "image size");
}

TEST(CpuPath, BadInputIsRefusedByName) {
  const TwoViews good = two_views(4, 11);
  SwitchedStereoLineMatcher stereo = cpu_stereo();
  SwitchedMotionLineMatcher motion = cpu_motion();

  TwoViews bad = good;
  bad.first.lines[1] = line(kNaN, 1.0F, 5.0F, 5.0F);
  expect_refused([&] { match(stereo, bad); }, "SwitchedStereoLineMatcher's left side got line 1");
  expect_refused([&] { match(motion, bad); }, "SwitchedMotionLineMatcher's new frame got line 1");
  bad = good;
  bad.second.images.img = bad.second.images.img.rowRange(1, kHeight);
  expect_refused([&] { match(stereo, bad); }, "right side got gradients of");
  expect_refused([&] { match(motion, bad); }, "previous frame got gradients of");
  bad.second.images = LineImages();
  expect_refused([&] { match(stereo, bad); }, "three 2-D images");

  const Lines& lines = good.first.lines;
  const cv::Mat full = describe(good.first, lsfm::LrSpec());
  cv::Mat doubles;
  full.convertTo(doubles, CV_64F);
  for (const cv::Mat& wrong : {cv::Mat(), full.rowRange(0, 1), full.colRange(0, 39), doubles}) {
    expect_refused([&] { stereo.match_descriptors(wrong, lines, full, lines); },
                   "left side needs a CV_32FC1 row of 40");
    expect_refused([&] { stereo.match_descriptors(full, lines, wrong, lines); }, "right side needs");
    expect_refused([&] { motion.match_descriptors(full, lines, wrong, lines, Vec2f(0.0F, 0.0F)); },
                   "previous frame needs");
  }
  const Lines not_finite(lines.size(), line(kNaN, 1.0F, 5.0F, 5.0F));
  expect_refused([&] { stereo.match_descriptors(full, not_finite, full, lines); }, "got line 0");
  expect_refused([&] { motion.match_descriptors(full, lines, full, lines, Vec2f(kNaN, 0.0F)); }, "finite movement");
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

template <class Matcher>
void expect_device_equals_cpu(Matcher& device, Matcher host, const TwoViews& views) {
  const LineMatches expected = match(host, views);
  const LineMatches from_images = match(device, views);
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  expect_same(from_images, expected);
  const LineMatches from_descriptors = match_descriptors(device, views);
  ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
  expect_same(from_descriptors, expected);
}

TEST(DevicePath, StereoDeviceMatchesCpu) {
  if (!have_device()) return;
  for (std::size_t i = 0; i != kStereoSpecs.size(); ++i) {
    SwitchedStereoLineMatcher device(kStereoSpecs[i], policy_of(BackendMode::kCuda));
    // One matcher for changing numbers of lines and types of images.
    for (const auto& [count, integers] : {std::pair(2000, true), std::pair(1, true), std::pair(300, false)}) {
      SCOPED_TRACE("spec " + std::to_string(i) + ", " + std::to_string(count) + " lines");
      expect_device_equals_cpu(device, cpu_stereo(kStereoSpecs[i]), two_views(count, 12, integers));
    }
  }
}

TEST(DevicePath, MotionDeviceMatchesCpu) {
  if (!have_device()) return;
  for (std::size_t i = 0; i != kMotionSpecs.size(); ++i) {
    SwitchedMotionLineMatcher device(kMotionSpecs[i], policy_of(BackendMode::kCuda));
    for (const auto& [count, integers] : {std::pair(2000, true), std::pair(1, true), std::pair(300, false)}) {
      SCOPED_TRACE("spec " + std::to_string(i) + ", " + std::to_string(count) + " lines");
      expect_device_equals_cpu(device, cpu_motion(kMotionSpecs[i]), two_views(count, 13, integers));
    }
  }
}

TEST(DevicePath, TheRankingOfCandidates) {
  if (!have_device()) return;
  SwitchedStereoLineMatcher stereo(stereo_spec(), policy_of(BackendMode::kCuda));
  SwitchedMotionLineMatcher motion(motion_spec(), policy_of(BackendMode::kCuda));
  check_ranking(stereo, motion);
  EXPECT_EQ(stereo.backend(), Backend::kCuda) << stereo.choice().reason;
  EXPECT_EQ(motion.backend(), Backend::kCuda) << motion.choice().reason;
}

TEST(DevicePath, TheSidesMayDifferInTypeAndSize) {
  if (!have_device()) return;
  const TwoViews views = mixed_views(300, 17);
  SwitchedStereoLineMatcher stereo(stereo_spec(), policy_of(BackendMode::kCuda));
  SwitchedMotionLineMatcher motion(motion_spec(), policy_of(BackendMode::kCuda));
  expect_device_equals_cpu(stereo, cpu_stereo(), views);
  expect_device_equals_cpu(motion, cpu_motion(), views);
}

TEST(DevicePath, ALineWithoutASampleHasNoMatch) {
  if (!have_device()) return;
  SwitchedStereoLineMatcher device(long_step_spec(), policy_of(BackendMode::kCuda));
  expect_device_equals_cpu(device, cpu_stereo(long_step_spec()), short_line_views());
}

/// @brief Upright lines whose sides nearly all overlap: about half of all pairs are kept, eight times what the
/// device's list expects.
TwoViews overlapping_views(int count) {
  cv::RNG rng(14);
  TwoViews views = two_views(1, 14);
  views.first.lines.clear();
  views.second.lines.clear();
  for (int i = 0; i != count; ++i) {
    const float x = rng.uniform(40.0F, 600.0F);
    const float y = rng.uniform(20.0F, 60.0F);
    views.first.lines.push_back(line(x, y, x, y + 300.0F));
    views.second.lines.push_back(line(x - 12.0F, y, x - 12.0F, y + 300.0F));
  }
  return views;
}

TEST(DevicePath, NearlyEveryPairIsKept) {
  if (!have_device()) return;
  // A launch compares the descriptors of 6.7 million pairs; 4000 lines per side keep about 8 million.
  for (const int count : {1500, 4000}) {
    SwitchedStereoLineMatcher device(stereo_spec(), policy_of(BackendMode::kCuda));
    expect_device_equals_cpu(device, cpu_stereo(), overlapping_views(count));
  }
}

TEST(DevicePath, PairsBeyondOneLaunchAreTested) {
  if (!have_device()) return;
  // A launch tests 2^28 pairs, those of 14912 lines with 18000.
  TwoViews views = two_views(12000, 19);
  const Lines more = random_lines(4000, 20);
  views.first.lines.insert(views.first.lines.end(), more.begin(), more.end());
  const StereoMatcherSpec spec = stereo_spec(20.0F, 2.0F);
  SwitchedStereoLineMatcher device(spec, policy_of(BackendMode::kCuda));
  expect_device_equals_cpu(device, cpu_stereo(spec), views);
}

TEST(DevicePath, LinesBeyondOneLaunchAreDescribed) {
  if (!have_device()) return;
  // A launch samples the four rows of 2^18 lines. The last ones, of the next launch, are those with a match.
  TwoViews views = two_views(40, 21);
  Lines many(std::size_t{1} << 18, line(20.0F, 400.0F, 23.0F, 400.0F));
  many.insert(many.end(), views.first.lines.begin(), views.first.lines.end());
  views.first.lines = many;
  SwitchedStereoLineMatcher device(stereo_spec(), policy_of(BackendMode::kCuda));
  SwitchedStereoLineMatcher host = cpu_stereo();
  const LineMatches expected = match(host, views);
  EXPECT_GT(expected.size(), 30U);
  expect_same(match(device, views), expected);
  EXPECT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
}

TEST(DevicePath, NoKeptPairGivesNoMatch) {
  if (!have_device()) return;
  TwoViews views = two_views(1, 15);
  // The right line lies to the right of the left one.
  views.first.lines = {line(110.0F, 10.0F, 110.0F, 90.0F)};
  views.second.lines = {line(120.0F, 10.0F, 120.0F, 90.0F)};
  SwitchedStereoLineMatcher device(stereo_spec(), policy_of(BackendMode::kCuda));
  EXPECT_TRUE(match(device, views).empty());
  EXPECT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
}

TEST(DevicePath, DescriptorsWithGapsBetweenTheRows) {
  if (!have_device()) return;
  const TwoViews views = two_views(50, 16);
  SwitchedStereoLineMatcher host = cpu_stereo();
  const LineMatches expected = match(host, views);
  const auto spread = [](const cv::Mat& m) {
    cv::Mat wide(m.rows, m.cols + 3, CV_32FC1, cv::Scalar(kNaN));
    cv::Mat part = wide.colRange(0, m.cols);
    m.copyTo(part);
    return part;
  };
  SwitchedStereoLineMatcher device(stereo_spec(), policy_of(BackendMode::kCuda));
  expect_same(device.match_descriptors(spread(describe(views.first, lsfm::LrSpec())), views.first.lines,
                                       spread(describe(views.second, lsfm::LrSpec())), views.second.lines),
              expected);
  EXPECT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
}

#endif

}  // namespace
