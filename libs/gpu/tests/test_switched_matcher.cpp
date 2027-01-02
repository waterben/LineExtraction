/// @file test_switched_matcher.cpp
/// @brief Tests of the descriptor matcher that follows the backend policy

#include <gpu/calibration.hpp>
#include <gpu/detail/match_graph.hpp>
#include <gpu/environment.hpp>
#include <gpu/matcher.hpp>

#include <gtest/gtest.h>

#include <algorithm>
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
using lsfm::MatcherSpec;
using lsfm::MatchGraph;
using lsfm::SwitchedMatcher;
using lsfm::detail::graph_from_neighbors;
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
  EXPECT_EQ(matcher.choice().reason, "there is no pair of descriptors to compare");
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

TEST(CpuPath, ADistanceThatIsNoNumberComesLast) {
#if defined(LSFM_FAST_MATH)
  GTEST_SKIP() << "a fast-math build does not tell such a distance apart";
#endif
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const cv::Mat queries = points({0.0F});
  const cv::Mat candidates = points({5.0F, nan, 1.0F, 3.0F});

  SwitchedMatcher nearest = cpu_matcher(spec_of(3));
  const MatchGraph& graph = nearest.match(queries, candidates);
  ASSERT_EQ(graph.distances.size(), 3U);
  EXPECT_EQ(graph.distances[0].matchIdx, 2);
  EXPECT_EQ(graph.distances[1].matchIdx, 3);
  EXPECT_EQ(graph.distances[2].matchIdx, 0);

  // A radius asked for after an unlimited search leaves it out too.
  std::vector<lsfm::FdMat<float>> q;
  std::vector<lsfm::FdMat<float>> c;
  lsfm::FdMat<float>::create(queries, q);
  lsfm::FdMat<float>::create(candidates, c);
  lsfm::FmBruteForce<float, lsfm::FdMat<float>> all(0.0F, 0);
  all.train(q, c);
  std::vector<lsfm::DescriptorMatch<float>> within;
  all.radius(within, 4.0F);
  ASSERT_EQ(within.size(), 2U);
  EXPECT_EQ(within[0].matchIdx, 2);
  EXPECT_EQ(within[1].matchIdx, 3);
  within.clear();  // radius() appends
  all.radius(within, 100.0F);
  EXPECT_EQ(within.size(), 3U);

  // A search radius drops it with the ones too far.
  SwitchedMatcher bounded = cpu_matcher(spec_of(0, 10.0F));
  EXPECT_EQ(bounded.match(queries, candidates).distances.size(), 3U);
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
  EXPECT_EQ(matcher.choice().reason, "mode auto, the size 40 is below the min_pixels 100");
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

/// @brief What a device returns for the input: per included query, the positions among the included candidates of its
/// `k` nearest, -1 where there are fewer. The nearest is written last, so the graph has to order them itself.
cv::Mat neighbors_of(
    const cv::Mat& queries, const cv::Mat& candidates, int k, const Mask& query_mask, const Mask& candidate_mask) {
  const MatchGraph all = brute_force(queries, candidates, spec_of(0), query_mask, candidate_mask);
  std::vector<int> position(static_cast<std::size_t>(candidates.rows), -1);
  int included = 0;
  for (std::size_t j = 0; j != position.size(); ++j) {
    if (candidate_mask.empty() || candidate_mask[j] != 0) position[j] = included++;
  }
  // The device is asked for no more candidates than there are.
  k = std::min(k, included);
  cv::Mat neighbors;
  for (std::size_t q = 0; q != static_cast<std::size_t>(queries.rows); ++q) {
    if (!query_mask.empty() && query_mask[q] == 0) continue;
    cv::Mat row(1, k, CV_32SC1, cv::Scalar(-1));
    for (std::size_t j = 0; j != static_cast<std::size_t>(k) && all.relations[q] + j != all.relations[q + 1]; ++j) {
      row.at<int>(0, k - 1 - static_cast<int>(j)) =
          position[static_cast<std::size_t>(all.distances[all.relations[q] + j].matchIdx)];
    }
    neighbors.push_back(row);
  }
  return neighbors;
}

TEST(GraphFromNeighbors, EqualsTheCpuMatcher) {
  const cv::Mat queries = descriptors(14, 8, 27);
  const cv::Mat candidates = descriptors(17, 8, 28);
  const std::vector<std::pair<Mask, Mask>> masks{{{}, {}},
                                                 {every_third_out(14, 1), {}},
                                                 {{}, every_third_out(17, 0)},
                                                 {every_third_out(14, 0), every_third_out(17, 2)}};
  for (const auto& [query_mask, candidate_mask] : masks) {
    for (const int k : {1, 2, 5, 20}) {
      for (const float radius : {0.0F, 0.9F}) {
        SCOPED_TRACE("k " + std::to_string(k) + ", radius " + std::to_string(radius));
        const MatcherSpec spec = spec_of(k, radius);
        const cv::Mat neighbors = neighbors_of(queries, candidates, k, query_mask, candidate_mask);
        const auto graph = graph_from_neighbors(queries, candidates, query_mask, candidate_mask, neighbors, spec);
        expect_same(graph.value_or(MatchGraph()), brute_force(queries, candidates, spec, query_mask, candidate_mask));
      }
    }
  }
  // The maximum distance above drops some matches and keeps some, so it is really applied.
  const std::size_t kept = brute_force(queries, candidates, spec_of(5, 0.9F)).distances.size();
  EXPECT_GT(kept, 0U);
  EXPECT_LT(kept, 14U * 5U);
}

TEST(GraphFromNeighbors, AMissingNeighborGivesNoGraph) {
  const cv::Mat queries = points({0.0F, 5.0F});
  const cv::Mat candidates = points({1.0F, 3.0F});
  EXPECT_TRUE(graph_from_neighbors(queries, candidates, {}, {}, (cv::Mat_<int>(2, 1) << 0, 1), spec_of(1)));
  EXPECT_FALSE(graph_from_neighbors(queries, candidates, {}, {}, (cv::Mat_<int>(2, 1) << 0, -1), spec_of(1)));
}

TEST(GraphFromNeighbors, EqualDistancesAreOrderedByCandidate) {
  // Both candidates are one away from the query.
  const cv::Mat queries = points({0.0F});
  const cv::Mat candidates = points({1.0F, -1.0F});
  const cv::Mat neighbors = (cv::Mat_<int>(1, 2) << 1, 0);
  const MatchGraph graph =
      graph_from_neighbors(queries, candidates, {}, {}, neighbors, spec_of(2)).value_or(MatchGraph());
  ASSERT_EQ(graph.distances.size(), 2U);
  EXPECT_EQ(graph.distances[0].matchIdx, 0);
  EXPECT_EQ(graph.distances[1].matchIdx, 1);
}

TEST(GraphFromNeighbors, NeighborsThatDoNotFitTheInputAreRefused) {
  const cv::Mat queries = points({0.0F, 1.0F});
  const cv::Mat candidates = points({1.0F, 3.0F});
  const auto refused = [&](const cv::Mat& neighbors, const Mask& candidate_mask = {}) {
    EXPECT_THROW(
        static_cast<void>(graph_from_neighbors(queries, candidates, {}, candidate_mask, neighbors, spec_of(1))),
        std::runtime_error);
  };
  refused((cv::Mat_<int>(2, 1) << 0, 2));
  // A position among the included candidates, of which the mask leaves one.
  refused((cv::Mat_<int>(2, 1) << 0, 1), Mask{0, 1});
  refused((cv::Mat_<int>(1, 1) << 0));
  refused(cv::Mat_<float>(2, 1, 0.0F));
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

#if defined(LSFM_WITH_CUDA)

/// @brief The relative difference of two distances up to which the device and the CPU may disagree.
constexpr float kTolerance = 1e-4F;

/// @brief The largest number of neighbors the device cases ask for.
constexpr int kMostNeighbors = 5;

/// @brief Random descriptors, one per row, each of length 1 as LBD descriptors are.
cv::Mat unit_descriptors(int rows, int cols, std::uint64_t seed) {
  cv::Mat m = descriptors(rows, cols, seed);
  for (int i = 0; i != rows; ++i) cv::normalize(m.row(i), m.row(i));
  return m;
}

/// @brief Expect one query's device matches to be the CPU's.
///
/// `cpu` holds every query's neighbors without a maximum distance, at least one more than `k` where there are that
/// many, so that the next distance says whether a candidate is the only one at its distance.
void expect_device_query(const MatchGraph& device,
                         const MatchGraph& cpu,
                         std::size_t query,
                         int k,
                         float radius,
                         std::size_t& same_checked) {
  const std::size_t begin = cpu.relations[query];
  const std::size_t end = cpu.relations[query + 1];
  const std::size_t wanted = std::min(static_cast<std::size_t>(k), end - begin);
  // A candidate within the tolerance of the maximum distance may be kept on one side and dropped on the other.
  std::size_t at_least = 0;
  std::size_t at_most = 0;
  for (std::size_t i = 0; i != wanted; ++i) {
    const float distance = cpu.distances[begin + i].distance;
    if (radius == 0.0F || distance <= radius * (1.0F - kTolerance)) ++at_least;
    if (radius == 0.0F || distance <= radius * (1.0F + kTolerance)) ++at_most;
  }
  const std::size_t first = device.relations[query];
  const std::size_t count = device.relations[query + 1] - first;
  ASSERT_GE(count, at_least) << "query " << query;
  ASSERT_LE(count, at_most) << "query " << query;

  for (std::size_t i = 0; i != count; ++i) {
    const auto& actual = device.distances[first + i];
    const auto& expected = cpu.distances[begin + i];
    ASSERT_EQ(actual.queryIdx, static_cast<int>(query));
    ASSERT_NEAR(actual.distance, expected.distance, kTolerance * expected.distance) << "query " << query;
    const float margin = kTolerance * expected.distance;
    const bool apart_below = i == 0 || expected.distance - cpu.distances[begin + i - 1].distance > margin;
    const bool apart_above = begin + i + 1 == end || cpu.distances[begin + i + 1].distance - expected.distance > margin;
    if (apart_below && apart_above) {
      ASSERT_EQ(actual.matchIdx, expected.matchIdx) << "query " << query << ", match " << i;
      ++same_checked;
    }
  }
}

/// @brief Expect the device to match as the CPU does for every number of neighbors, without and with a maximum
/// distance.
void expect_device_equals_cpu(const cv::Mat& queries,
                              const cv::Mat& candidates,
                              const Mask& query_mask = {},
                              const Mask& candidate_mask = {}) {
  SwitchedMatcher host = cpu_matcher(spec_of(kMostNeighbors + 1));
  const MatchGraph& cpu = host.match(queries, candidates, query_mask, candidate_mask);
  ASSERT_EQ(host.backend(), Backend::kCpu);
  ASSERT_FALSE(cpu.distances.empty());

  // The median of the nearest distances: a maximum distance that keeps some matches and drops others.
  std::vector<float> nearest;
  for (std::size_t q = 0; q + 1 < cpu.relations.size(); ++q) {
    if (cpu.relations[q] != cpu.relations[q + 1]) nearest.push_back(cpu.distances[cpu.relations[q]].distance);
  }
  std::sort(nearest.begin(), nearest.end());
  const float median = nearest[nearest.size() / 2];

  for (const int k : {1, 2, kMostNeighbors}) {
    for (const float radius : {0.0F, median}) {
      SCOPED_TRACE(std::to_string(queries.rows) + " x " + std::to_string(candidates.rows) + " of " +
                   std::to_string(queries.cols) + ", k " + std::to_string(k) + ", radius " + std::to_string(radius));
      SwitchedMatcher device(spec_of(k, radius), policy_of(BackendMode::kCuda));
      const MatchGraph& graph = device.match(queries, candidates, query_mask, candidate_mask);
      ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
      ASSERT_EQ(graph.k, k);
      ASSERT_EQ(graph.relations.size(), cpu.relations.size());
      ASSERT_EQ(graph.relations.back(), graph.distances.size());
      float largest = 0.0F;
      for (const auto& match : graph.distances) largest = std::max(largest, match.distance);
      EXPECT_EQ(graph.radius, largest);

      std::size_t same_checked = 0;
      for (std::size_t q = 0; q + 1 < cpu.relations.size(); ++q) {
        ASSERT_NO_FATAL_FAILURE(expect_device_query(graph, cpu, q, k, radius, same_checked));
      }
      // Random descriptors are apart in distance, so nearly every match is held to the CPU's candidate.
      EXPECT_GE(same_checked * 10, graph.distances.size() * 9);
    }
  }
}

/// @brief True on a machine with a usable device; without one, skip the test, or fail it where the job requires a
/// device
bool have_device() {
  if (lsfm::cuda_available(0)) return true;
  if (!lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty()) {
    ADD_FAILURE() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
  } else {
    [] { GTEST_SKIP() << "no CUDA device"; }();
  }
  return false;
}

TEST(DevicePath, DeviceMatchesCpu) {
  if (!have_device()) return;
  const cv::Mat queries = unit_descriptors(3000, 72, 31);
  const cv::Mat candidates = unit_descriptors(2500, 72, 32);
  expect_device_equals_cpu(queries, candidates);
  expect_device_equals_cpu(queries, candidates, every_third_out(3000, 1), every_third_out(2500, 0));
  // One descriptor each, and fewer candidates than neighbors asked for.
  expect_device_equals_cpu(unit_descriptors(1, 72, 33), unit_descriptors(1, 72, 34));
  expect_device_equals_cpu(unit_descriptors(7, 72, 35), unit_descriptors(3, 72, 36));
  expect_device_equals_cpu(unit_descriptors(200, 8, 37), unit_descriptors(300, 8, 38));
  // A mask on one side only.
  expect_device_equals_cpu(unit_descriptors(200, 72, 43), unit_descriptors(300, 72, 44), every_third_out(200, 0));
  expect_device_equals_cpu(unit_descriptors(200, 72, 43), unit_descriptors(300, 72, 44), {}, every_third_out(300, 2));
  expect_device_equals_cpu(unit_descriptors(200, 200, 39), unit_descriptors(300, 200, 40));
}

TEST(DevicePath, OneMatcherFollowsChangingSizes) {
  if (!have_device()) return;
  // k = 2 has a result layout of its own on the device, which a single candidate leaves.
  SwitchedMatcher device(spec_of(2), policy_of(BackendMode::kCuda));
  SwitchedMatcher host = cpu_matcher(spec_of(2));
  const std::vector<std::tuple<int, int, int>> sizes{
      {300, 400, 72}, {20, 30, 72}, {20, 1, 72}, {50, 40, 16}, {300, 400, 72}};
  for (const auto& [rows, candidate_rows, cols] : sizes) {
    SCOPED_TRACE(std::to_string(rows) + " x " + std::to_string(candidate_rows) + " of " + std::to_string(cols));
    const cv::Mat queries = unit_descriptors(rows, cols, 45);
    const cv::Mat candidates = unit_descriptors(candidate_rows, cols, 46);
    const MatchGraph& actual = device.match(queries, candidates);
    ASSERT_EQ(device.backend(), Backend::kCuda) << device.choice().reason;
    const MatchGraph& expected = host.match(queries, candidates);
    ASSERT_EQ(actual.relations, expected.relations);
    for (std::size_t i = 0; i != expected.distances.size(); ++i) {
      ASSERT_NEAR(actual.distances[i].distance, expected.distances[i].distance,
                  kTolerance * expected.distances[i].distance);
    }
  }
}

TEST(DevicePath, ADistanceTheDeviceCannotRankRunsOnTheCpu) {
  if (!have_device()) return;
  cv::Mat queries = unit_descriptors(5, 72, 47);
  const cv::Mat candidates = unit_descriptors(6, 72, 48);
  SwitchedMatcher matcher(spec_of(2), policy_of(BackendMode::kCuda));
  // A descriptor of a flat region is normalized by zero.
  queries.row(3).setTo(std::numeric_limits<float>::quiet_NaN());
  const std::vector<std::size_t> two_each = {0, 2, 4, 6, 8, 10};
  EXPECT_EQ(matcher.match(queries, candidates).relations, two_each);
  EXPECT_EQ(matcher.backend(), Backend::kCpu);
  EXPECT_NE(matcher.choice().reason.find("cannot rank"), std::string::npos) << matcher.choice().reason;
  // The device is still there for the next call.
  matcher.match(candidates, candidates);
  EXPECT_EQ(matcher.backend(), Backend::kCuda) << matcher.choice().reason;
}

TEST(DevicePath, ADeviceErrorRunsOnTheCpuAndSaysSo) {
  const cv::Mat queries = descriptors(5, 8, 41);
  const cv::Mat candidates = descriptors(6, 8, 42);
  BackendPolicy policy = policy_of(BackendMode::kCuda);
  policy.device = 1000;  // No machine has this many devices, so selecting it fails.
  SwitchedMatcher matcher(spec_of(2), policy, usable_device());
  const Mask query_mask = every_third_out(5, 1);
  // Twice: the failure leaves no state behind that the next call would trip over.
  for (int call = 0; call != 2; ++call) {
    expect_same(matcher.match(queries, candidates, query_mask),
                brute_force(queries, candidates, spec_of(2), query_mask));
    EXPECT_EQ(matcher.backend(), Backend::kCpu);
    const std::string& reason = matcher.choice().reason;
    EXPECT_EQ(reason.rfind("the device failed (", 0), 0U) << reason;
    EXPECT_NE(reason.find("); ran on the CPU"), std::string::npos) << reason;
  }
}

#endif

}  // namespace
