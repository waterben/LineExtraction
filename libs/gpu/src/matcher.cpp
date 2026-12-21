//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/matcher.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>

namespace lsfm {

namespace {

/// @brief Refuse a set that has rows but is not a matrix of `float` descriptors.
void check_set(const cv::Mat& set, const std::string& name) {
  if (set.rows != 0 && (set.dims != 2 || set.type() != CV_32FC1)) {
    throw std::invalid_argument("SwitchedMatcher needs the " + name + " descriptors as a 2-D CV_32FC1 matrix");
  }
}

/// @brief Refuse a mask that is neither empty nor one entry per descriptor.
void check_mask(const std::vector<uchar>& mask, int rows, const std::string& name) {
  if (!mask.empty() && mask.size() != static_cast<std::size_t>(rows)) {
    throw std::invalid_argument("SwitchedMatcher got a " + name + " mask of " + std::to_string(mask.size()) +
                                " entries for " + std::to_string(rows) + " descriptors");
  }
}

/// @brief The number of descriptors a mask includes.
std::uint64_t count_included(const std::vector<uchar>& mask, int rows) {
  if (mask.empty()) return static_cast<std::uint64_t>(rows);
  return static_cast<std::uint64_t>(std::count_if(mask.begin(), mask.end(), [](uchar entry) { return entry != 0; }));
}

/// @brief The graph of a call with no pair to compare, as `FmBruteForce` fills it.
MatchGraph no_matches(int queries, int candidates, int k) {
  MatchGraph graph(0.0F, k > 0 ? k : candidates);
  graph.relations.assign(static_cast<std::size_t>(queries) + 1, 0);
  return graph;
}

/// @brief Match on the CPU with `FmBruteForce`, whose descriptors reference the rows of the two matrices.
MatchGraph match_on_cpu(const cv::Mat& queries,
                        const cv::Mat& candidates,
                        const std::vector<uchar>& query_mask,
                        const std::vector<uchar>& candidate_mask,
                        const MatcherSpec& spec) {
  std::vector<FdMat<float>> query_descriptors;
  std::vector<FdMat<float>> candidate_descriptors;
  FdMat<float>::create(queries, query_descriptors);
  FdMat<float>::create(candidates, candidate_descriptors);

  FmBruteForce<float, FdMat<float>> matcher(spec.radius, spec.k);
  if (query_mask.empty() && candidate_mask.empty()) {
    matcher.train(query_descriptors, candidate_descriptors);
  } else {
    // FmBruteForce takes both masks or none; an empty one includes everything.
    const std::vector<uchar> all(std::max(query_descriptors.size(), candidate_descriptors.size()), 1);
    matcher.train(query_descriptors, candidate_descriptors, query_mask.empty() ? all : query_mask,
                  candidate_mask.empty() ? all : candidate_mask);
  }
  return matcher.graph();
}

}  // namespace

std::string matcher_operation(int descriptor_size) { return "match.l2." + std::to_string(descriptor_size); }

struct SwitchedMatcher::Impl {
  MatcherSpec spec;
  BackendPolicy policy;
  BackendContext context;
  BackendChoice choice{};
  MatchGraph graph{};

  Impl(const MatcherSpec& s, const BackendPolicy& p, const BackendContext& c) : spec(s), policy(p), context(c) {
    if (spec.k < 0) {
      throw std::invalid_argument("SwitchedMatcher needs k of at least 0, got " + std::to_string(spec.k));
    }
    // Not `radius < 0`, which is false for a value that is not a number.
    if (!(spec.radius >= 0.0F)) {
      throw std::invalid_argument("SwitchedMatcher needs a radius of at least 0, got " + std::to_string(spec.radius));
    }
    choice.reason = "nothing matched yet";
  }
};

SwitchedMatcher::SwitchedMatcher(const MatcherSpec& spec, const BackendPolicy& policy)
    : SwitchedMatcher(spec, policy, BackendContext::detect(policy)) {}

SwitchedMatcher::SwitchedMatcher(const MatcherSpec& spec, const BackendPolicy& policy, const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedMatcher::~SwitchedMatcher() = default;

const MatchGraph& SwitchedMatcher::match(const cv::Mat& queries,
                                         const cv::Mat& candidates,
                                         const std::vector<uchar>& query_mask,
                                         const std::vector<uchar>& candidate_mask) {
  check_set(queries, "query");
  check_set(candidates, "candidate");
  if (queries.rows != 0 && candidates.rows != 0 && queries.cols != candidates.cols) {
    throw std::invalid_argument("SwitchedMatcher got query descriptors of " + std::to_string(queries.cols) +
                                " values and candidate descriptors of " + std::to_string(candidates.cols));
  }
  check_mask(query_mask, queries.rows, "query");
  check_mask(candidate_mask, candidates.rows, "candidate");

  Impl& impl = *impl_;
  const std::uint64_t pairs =
      count_included(query_mask, queries.rows) * count_included(candidate_mask, candidates.rows);
  BackendChoice choice;
  if (pairs == 0) {
    choice = BackendChoice{Backend::kCpu, "there is no pair of descriptors to compare"};
  } else if (impl.spec.k == 0) {
    // The result is as large as the search itself, so the copy from a device and the sort would dominate.
    choice = BackendChoice{Backend::kCpu, "every candidate was asked for (k = 0), which runs on the CPU"};
  } else {
    Workload work;
    work.operation = matcher_operation(queries.cols);
    work.pixels = pairs;
    choice = choose_backend(impl.policy, work, impl.context);
  }

  if (choice.backend == Backend::kCuda) {
    choice = BackendChoice{Backend::kCpu, "this build has no CUDA matcher"};
  }

  impl.graph = pairs == 0 ? no_matches(queries.rows, candidates.rows, impl.spec.k)
                          : match_on_cpu(queries, candidates, query_mask, candidate_mask, impl.spec);
  impl.choice = std::move(choice);
  return impl.graph;
}

const MatchGraph& SwitchedMatcher::matches() const { return impl_->graph; }

Backend SwitchedMatcher::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedMatcher::choice() const { return impl_->choice; }

const MatcherSpec& SwitchedMatcher::spec() const { return impl_->spec; }

}  // namespace lsfm
