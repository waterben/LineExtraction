//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file matcher.hpp
/// @brief A brute-force descriptor matcher that runs on the CPU or on a CUDA device, as the backend policy decides per
/// call.

#pragma once

#include <gpu/backend.hpp>
#include <lfd/FeatureDescriptor.hpp>
#include <lfd/FeatureMatcher.hpp>
#include <opencv2/core.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Which matches a switched matcher keeps per query.
struct MatcherSpec {
  int k = 1;            ///< @brief The number of nearest candidates per query; 0 keeps every candidate
  float radius = 0.0F;  ///< @brief The largest distance of a match; 0 sets none
};

/// @brief What a match yields: the graph the CPU matcher `FmBruteForce` of `lib_lfd` fills.
using MatchGraph = FmBruteForce<float, FdMat<float>>::Graph;

/// @brief The operation name a switched matcher asks the policy about.
/// @param descriptor_size The number of values of one descriptor.
/// @return `match.l2.<size>`, such as `match.l2.72`.
[[nodiscard]] std::string matcher_operation(int descriptor_size);

/// @brief A brute-force matcher of `float` descriptors by L2 distance that runs where the backend policy says.
///
/// Descriptors are the rows of a `CV_32FC1` matrix. The CPU path is `FmBruteForce<float, FdMat<float>>`: per query,
/// the candidates in increasing distance, the first `k` of them, and of those the ones no farther than `radius`. The
/// policy is asked with the number of query and candidate pairs the masks include as its size, so `min_pixels` counts
/// pairs for matching. `k` = 0 runs on the CPU in every mode, and so does a call that leaves no pair to compare. A
/// build without CUDA runs on the CPU in every mode.
///
/// On a device the search chooses the candidates, and the host computes their distances with `FdMat<float>::distance`
/// and applies the maximum distance and the order. Where the device fails, or finds fewer than `k` candidates because
/// a distance is not a finite `float`, the call runs on the CPU and the reason says so.
class SwitchedMatcher {
 public:
  /// @brief Create a matcher that decides per call with the policy and this machine's context.
  /// @param spec Which matches to keep.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When `k` is negative or `radius` is negative or not a number.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedMatcher(const MatcherSpec& spec = MatcherSpec(), const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a matcher that decides with a given context, which tests and the calibration use.
  /// @param spec Which matches to keep.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the matcher.
  /// @throws std::invalid_argument When `k` is negative or `radius` is negative or not a number.
  SwitchedMatcher(const MatcherSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the matcher and the state it holds.
  ~SwitchedMatcher();

  /// @brief A matcher holds device state and is not copyable.
  SwitchedMatcher(const SwitchedMatcher&) = delete;

  /// @brief A matcher holds device state and is not assignable.
  /// @return The matcher assigned to; the function is deleted.
  SwitchedMatcher& operator=(const SwitchedMatcher&) = delete;

  /// @brief Match every query descriptor against the candidate descriptors.
  /// @param queries The query descriptors, one per row, `CV_32FC1`; a matrix of no rows is an empty set of any type.
  /// @param candidates The candidate descriptors, one per row, with the columns of `queries`; no rows is an empty set.
  /// @param query_mask Per query, non-zero to match it; empty matches every query.
  /// @param candidate_mask Per candidate, non-zero to consider it; empty considers every candidate.
  /// @return The matches, `matches()`; an empty or wholly masked set gives none.
  /// @throws std::invalid_argument When a set with rows is not a 2-D `CV_32FC1` matrix, two sets with rows differ in
  /// columns, or a mask that is not empty has another length than its set.
  const MatchGraph& match(const cv::Mat& queries,
                          const cv::Mat& candidates,
                          const std::vector<uchar>& query_mask = {},
                          const std::vector<uchar>& candidate_mask = {});

  /// @brief The matches of the last `match`.
  /// @return The graph; it has no match and no boundary before the first call, and the next call replaces it.
  [[nodiscard]] const MatchGraph& matches() const;

  /// @brief The backend of the last `match`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last `match` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief Which matches this matcher keeps.
  /// @return The spec it was created with.
  [[nodiscard]] const MatcherSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
