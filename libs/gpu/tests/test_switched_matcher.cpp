/// @file test_switched_matcher.cpp
/// @brief Tests of the descriptor matcher that follows the backend policy

#include <gpu/calibration.hpp>
#include <gpu/matcher.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::MatcherSpec;
using lsfm::MatchGraph;
using lsfm::SwitchedMatcher;
using Mask = std::vector<uchar>;

/// @brief Random descriptors, one per row.
cv::Mat descriptors(int rows, int cols, std::uint64_t seed) {
  cv::Mat m(rows, cols, CV_32FC1);
  cv::RNG rng(seed);
  rng.fill(m, cv::RNG::UNIFORM, 0.0, 1.0);
  return m;
}

/// @brief Descriptors of one column, so their distances can be read off the values.
cv::Mat points(const std::vector<float>& values) { return cv::Mat(values, true); }

/// @brief A mask that leaves out every third entry, starting with `first`.
Mask every_third_out(int size, int first) {
  Mask mask(static_cast<std::size_t>(size), 1);
  for (int i = first; i < size; i += 3) mask[static_cast<std::size_t>(i)] = 0;
  return mask;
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

MatcherSpec spec_of(int k, float radius = 0.0F) {
  MatcherSpec spec;
  spec.k = k;
  spec.radius = radius;
  return spec;
}

SwitchedMatcher cpu_matcher(const MatcherSpec& spec) { return {spec, policy_of(BackendMode::kCpu), no_device()}; }

/// @brief What the CPU matcher of `lib_lfd` returns for the same input.
MatchGraph brute_force(const cv::Mat& queries,
                       const cv::Mat& candidates,
                       const MatcherSpec& spec,
                       Mask query_mask = {},
                       Mask candidate_mask = {}) {
  std::vector<lsfm::FdMat<float>> q;
  std::vector<lsfm::FdMat<float>> c;
  lsfm::FdMat<float>::create(queries, q);
  lsfm::FdMat<float>::create(candidates, c);
  lsfm::FmBruteForce<float, lsfm::FdMat<float>> matcher(spec.radius, spec.k);
  if (query_mask.empty() && candidate_mask.empty()) {
    matcher.train(q, c);
  } else {
    if (query_mask.empty()) query_mask.assign(q.size(), 1);
    if (candidate_mask.empty()) candidate_mask.assign(c.size(), 1);
    matcher.train(q, c, query_mask, candidate_mask);
  }
  return matcher.graph();
}

void expect_same(const MatchGraph& actual, const MatchGraph& expected) {
  EXPECT_EQ(actual.k, expected.k);
  EXPECT_EQ(actual.radius, expected.radius);
  EXPECT_EQ(actual.relations, expected.relations);
  ASSERT_EQ(actual.distances.size(), expected.distances.size());
  for (std::size_t i = 0; i != actual.distances.size(); ++i) {
    EXPECT_EQ(actual.distances[i].queryIdx, expected.distances[i].queryIdx) << "match " << i;
    EXPECT_EQ(actual.distances[i].matchIdx, expected.distances[i].matchIdx) << "match " << i;
    EXPECT_EQ(actual.distances[i].distance, expected.distances[i].distance) << "match " << i;
  }
}

void expect_no_match(const SwitchedMatcher& matcher, int queries) {
  EXPECT_TRUE(matcher.matches().distances.empty());
  EXPECT_EQ(matcher.matches().relations, std::vector<std::size_t>(static_cast<std::size_t>(queries) + 1, 0));
  EXPECT_EQ(matcher.matches().radius, 0.0F);
  EXPECT_EQ(matcher.backend(), Backend::kCpu);
  EXPECT_FALSE(matcher.choice().reason.empty());
}

TEST(CpuPath, HandComputedNeighborsAndBoundaries) {
  const cv::Mat queries = points({0.0F, 10.0F});
  const cv::Mat candidates = points({1.0F, 3.0F, 9.0F});

  SwitchedMatcher matcher = cpu_matcher(spec_of(2));
  const MatchGraph& graph = matcher.match(queries, candidates);
  EXPECT_EQ(&graph, &matcher.matches());
  EXPECT_EQ(graph.relations, (std::vector<std::size_t>{0, 2, 4}));
  ASSERT_EQ(graph.distances.size(), 4U);
  const std::vector<int> expected_candidates{0, 1, 2, 1};
  const std::vector<float> expected_distances{1.0F, 3.0F, 1.0F, 7.0F};
  for (std::size_t i = 0; i != 4U; ++i) {
    EXPECT_EQ(graph.distances[i].queryIdx, static_cast<int>(i / 2));
    EXPECT_EQ(graph.distances[i].matchIdx, expected_candidates[i]);
    EXPECT_EQ(graph.distances[i].distance, expected_distances[i]);
  }

  // A distance equal to the maximum is kept, a larger one dropped.
  SwitchedMatcher bounded = cpu_matcher(spec_of(2, 3.0F));
  EXPECT_EQ(bounded.match(queries, candidates).relations, (std::vector<std::size_t>{0, 2, 3}));
}

TEST(CpuPath, NeighborsEqualTheBruteForceMatcher) {
  const cv::Mat queries = descriptors(23, 16, 1);
  const cv::Mat candidates = descriptors(31, 16, 2);
  for (const int k : {1, 2, 5, 50}) {
    for (const float radius : {0.0F, 1.3F}) {
      SCOPED_TRACE("k " + std::to_string(k) + ", radius " + std::to_string(radius));
      SwitchedMatcher matcher = cpu_matcher(spec_of(k, radius));
      expect_same(matcher.match(queries, candidates), brute_force(queries, candidates, spec_of(k, radius)));
    }
  }
  // The maximum distance above drops some matches and keeps some, so it is really applied.
  SwitchedMatcher bounded = cpu_matcher(spec_of(5, 1.3F));
  const std::size_t kept = bounded.match(queries, candidates).distances.size();
  EXPECT_GT(kept, 0U);
  EXPECT_LT(kept, 23U * 5U);
}

TEST(CpuPath, EveryCandidateEqualsTheBruteForceMatcher) {
  const cv::Mat queries = descriptors(7, 8, 3);
  const cv::Mat candidates = descriptors(11, 8, 4);
  for (const float radius : {0.0F, 1.0F}) {
    SwitchedMatcher matcher = cpu_matcher(spec_of(0, radius));
    expect_same(matcher.match(queries, candidates), brute_force(queries, candidates, spec_of(0, radius)));
  }
}

TEST(CpuPath, MasksEqualTheBruteForceMatcher) {
  const cv::Mat queries = descriptors(14, 8, 5);
  const cv::Mat candidates = descriptors(17, 8, 6);
  const Mask query_mask = every_third_out(14, 1);
  const Mask candidate_mask = every_third_out(17, 0);
  for (const int k : {0, 3}) {
    for (const float radius : {0.0F, 1.0F}) {
      SCOPED_TRACE("k " + std::to_string(k) + ", radius " + std::to_string(radius));
      const MatcherSpec spec = spec_of(k, radius);
      SwitchedMatcher matcher = cpu_matcher(spec);
      expect_same(matcher.match(queries, candidates, query_mask, candidate_mask),
                  brute_force(queries, candidates, spec, query_mask, candidate_mask));
      expect_same(matcher.match(queries, candidates, query_mask), brute_force(queries, candidates, spec, query_mask));
      expect_same(matcher.match(queries, candidates, {}, candidate_mask),
                  brute_force(queries, candidates, spec, {}, candidate_mask));
    }
  }
}

TEST(CpuPath, RegionsOfLargerMatricesAreMatched) {
  const cv::Mat parent = descriptors(20, 12, 7);
  const cv::Mat queries = parent(cv::Rect(2, 1, 8, 6));
  const cv::Mat candidates = parent(cv::Rect(1, 9, 8, 10));
  SwitchedMatcher matcher = cpu_matcher(spec_of(3));
  expect_same(matcher.match(queries, candidates), brute_force(queries.clone(), candidates.clone(), spec_of(3)));
}

TEST(CpuPath, ASecondMatchReplacesTheFirst) {
  SwitchedMatcher matcher = cpu_matcher(spec_of(2));
  matcher.match(descriptors(9, 8, 8), descriptors(12, 8, 9));
  const cv::Mat queries = descriptors(4, 6, 10);
  const cv::Mat candidates = descriptors(5, 6, 11);
  matcher.match(queries, candidates);
  expect_same(matcher.matches(), brute_force(queries, candidates, spec_of(2)));
}

TEST(CpuPath, SpecAndStateBeforeTheFirstMatch) {
  const SwitchedMatcher matcher(spec_of(4, 2.5F), policy_of(BackendMode::kCpu));
  EXPECT_EQ(matcher.spec().k, 4);
  EXPECT_EQ(matcher.spec().radius, 2.5F);
  EXPECT_EQ(matcher.backend(), Backend::kCpu);
  EXPECT_FALSE(matcher.choice().reason.empty());
  EXPECT_TRUE(matcher.matches().distances.empty());
  EXPECT_EQ(MatcherSpec().k, 1);
  EXPECT_EQ(MatcherSpec().radius, 0.0F);
}

TEST(CpuPath, OperationNameCarriesTheDescriptorSize) {
  EXPECT_EQ(lsfm::matcher_operation(72), "match.l2.72");
  EXPECT_EQ(lsfm::matcher_operation(8), "match.l2.8");
}

TEST(CpuPath, EveryModeWithoutADeviceRunsOnTheCpuAndSaysWhy) {
  const cv::Mat queries = descriptors(5, 8, 12);
  const cv::Mat candidates = descriptors(6, 8, 13);
  const std::vector<std::pair<BackendMode, std::string>> modes{
      {BackendMode::kCpu, "mode cpu"},
      {BackendMode::kCuda, "mode cuda requested but CUDA is unavailable"},
      {BackendMode::kAuto, "mode auto without a usable CUDA device"}};
  for (const auto& [mode, reason] : modes) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 1;
    SwitchedMatcher matcher(spec_of(2), policy, no_device());
    expect_same(matcher.match(queries, candidates), brute_force(queries, candidates, spec_of(2)));
    EXPECT_EQ(matcher.backend(), Backend::kCpu);
    EXPECT_EQ(matcher.choice().reason, reason);
  }
}

TEST(CpuPath, EveryCandidateStaysOnTheCpuInEveryMode) {
  const cv::Mat queries = descriptors(5, 8, 14);
  const cv::Mat candidates = descriptors(6, 8, 15);
  for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
    BackendPolicy policy = policy_of(mode);
    policy.min_pixels = 1;
    SwitchedMatcher matcher(spec_of(0), policy, usable_device());
    matcher.match(queries, candidates);
    EXPECT_EQ(matcher.backend(), Backend::kCpu);
    EXPECT_NE(matcher.choice().reason.find("every candidate"), std::string::npos) << matcher.choice().reason;
  }
}

TEST(CpuPath, TheThresholdCountsTheIncludedPairs) {
  // 10 queries and 20 candidates are 200 pairs; the masks leave 5 and 8, which are 40.
  const cv::Mat queries = descriptors(10, 8, 16);
  const cv::Mat candidates = descriptors(20, 8, 17);
  Mask query_mask(10, 0);
  Mask candidate_mask(20, 0);
  for (std::size_t i = 0; i != 5U; ++i) query_mask[i] = 1;
  for (std::size_t i = 0; i != 8U; ++i) candidate_mask[i] = 255;
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 100;
  SwitchedMatcher matcher(spec_of(2), policy, usable_device());
  matcher.match(queries, candidates, query_mask, candidate_mask);
  EXPECT_EQ(matcher.backend(), Backend::kCpu);
  EXPECT_EQ(matcher.choice().reason, "mode auto, 40 pixels are below the min_pixels 100");
}

TEST(CpuPath, TheCalibrationOfTheDescriptorSizeDecides) {
  // The GPU is never faster in this calibration, for descriptors of 8 values only.
  lsfm::Calibration calibration;
  calibration.set_samples("match.l2.8", {{1000, 1.0, 2.0}});
  BackendContext context = usable_device();
  context.calibration = &calibration;
  BackendPolicy policy = policy_of(BackendMode::kAuto);
  policy.min_pixels = 1;
  SwitchedMatcher matcher(spec_of(1), policy, context);
  matcher.match(descriptors(5, 8, 18), descriptors(6, 8, 19));
  EXPECT_EQ(matcher.backend(), Backend::kCpu);
  EXPECT_NE(matcher.choice().reason.find("calibration found no size"), std::string::npos) << matcher.choice().reason;
}

#if !defined(LSFM_WITH_CUDA)

TEST(CpuPath, ABuildWithoutCudaRunsOnTheCpuWhereCudaIsChosen) {
  const cv::Mat queries = descriptors(5, 8, 20);
  const cv::Mat candidates = descriptors(6, 8, 21);
  SwitchedMatcher matcher(spec_of(2), policy_of(BackendMode::kCuda), usable_device());
  expect_same(matcher.match(queries, candidates), brute_force(queries, candidates, spec_of(2)));
  EXPECT_EQ(matcher.backend(), Backend::kCpu);
  EXPECT_EQ(matcher.choice().reason, "this build has no CUDA matcher");
}

#endif

TEST(CpuPath, AnEmptySetGivesNoMatch) {
  // Mode cuda on a usable device: an empty set never reaches the device.
  SwitchedMatcher matcher(spec_of(3, 1.0F), policy_of(BackendMode::kCuda), usable_device());
  const cv::Mat full = descriptors(4, 8, 22);

  matcher.match(cv::Mat(), full);
  expect_no_match(matcher, 0);
  matcher.match(full, cv::Mat());
  expect_no_match(matcher, 4);
  EXPECT_EQ(matcher.matches().k, 3);
  matcher.match(cv::Mat(), cv::Mat());
  expect_no_match(matcher, 0);
  // An empty set of another type and width is still an empty set.
  matcher.match(full, cv::Mat(0, 5, CV_8UC3));
  expect_no_match(matcher, 4);
}

TEST(CpuPath, SetsThatTheMasksEmptyGiveNoMatch) {
  const cv::Mat queries = descriptors(4, 8, 23);
  const cv::Mat candidates = descriptors(6, 8, 24);
  for (const int k : {0, 2}) {
    SwitchedMatcher matcher(spec_of(k), policy_of(BackendMode::kCuda), usable_device());
    matcher.match(queries, candidates, Mask(4, 0));
    expect_no_match(matcher, 4);
    expect_same(matcher.matches(), brute_force(queries, candidates, spec_of(k), Mask(4, 0)));
    matcher.match(queries, candidates, {}, Mask(6, 0));
    expect_no_match(matcher, 4);
    expect_same(matcher.matches(), brute_force(queries, candidates, spec_of(k), {}, Mask(6, 0)));
  }
}

TEST(CpuPath, BadSpecIsRefused) {
  const BackendPolicy policy = policy_of(BackendMode::kCpu);
  EXPECT_THROW(SwitchedMatcher(spec_of(-1), policy), std::invalid_argument);
  EXPECT_THROW(SwitchedMatcher(spec_of(1, -0.5F), policy), std::invalid_argument);
  EXPECT_THROW(SwitchedMatcher(spec_of(1, std::numeric_limits<float>::quiet_NaN()), policy, no_device()),
               std::invalid_argument);
}

TEST(CpuPath, BadInputIsRefused) {
  SwitchedMatcher matcher = cpu_matcher(spec_of(1));
  const cv::Mat queries = descriptors(4, 8, 25);
  const cv::Mat candidates = descriptors(6, 8, 26);
  const auto refused = [&matcher](const cv::Mat& q, const cv::Mat& c, const Mask& qm = {}, const Mask& cm = {}) {
    EXPECT_THROW(matcher.match(q, c, qm, cm), std::invalid_argument);
  };
  refused(queries, descriptors(6, 9, 27));
  for (const int type : {CV_64FC1, CV_8UC1, CV_32FC2}) {
    refused(queries, cv::Mat::zeros(6, 8, type));
    refused(cv::Mat::zeros(4, 8, type), candidates);
  }
  // A set of the wrong type is refused even when the other one is empty.
  refused(cv::Mat::zeros(4, 8, CV_8UC1), cv::Mat());
  const int sizes[] = {2, 3, 4};
  refused(cv::Mat(3, sizes, CV_32FC1, cv::Scalar(0)), candidates);
  refused(queries, candidates, Mask(3, 1));
  refused(queries, candidates, {}, Mask(7, 1));
  refused(queries, cv::Mat(), Mask(3, 1));
}

}  // namespace
