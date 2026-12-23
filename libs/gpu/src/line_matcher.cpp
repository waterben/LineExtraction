//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "cpu_pairs.hpp"
#include "lr_inputs.hpp"
#include "match_kernel.hpp"
#include "switched_call.hpp"
#include <gpu/detail/line_matches.hpp>
#include <gpu/detail/line_pair_inputs.hpp>
#include <gpu/line_matcher.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <stdexcept>

namespace lsfm {

namespace {

using Lines = std::vector<LineSegment2f>;

constexpr const char* kNothingYet = "nothing matched yet";
constexpr const char* kNoDevicePath = "this build has no CUDA line matcher";
constexpr const char* kStereo = "SwitchedStereoLineMatcher";
constexpr const char* kMotion = "SwitchedMotionLineMatcher";

static_assert(detail::kLrDescriptorValues == SwitchedLrDescriptor::kValues);

/// @brief The lines of one view and what their descriptors come from: its images, or the descriptors themselves.
struct View {
  const Lines& lines;
  const LineImages* images = nullptr;
  const cv::Mat* descriptors = nullptr;
};

/// @brief Refuse images, lines or descriptors that do not fit together.
void check_view(const std::string& who, const View& view, const LrSpec& spec) {
  if (view.images != nullptr) {
    detail::check_lr_inputs(who, view.images->gx, view.images->gy, view.images->img, view.lines, spec);
    return;
  }
  const cv::Mat& given = *view.descriptors;
  if (view.lines.empty() && given.empty()) return;
  if (given.dims != 2 || given.type() != CV_32FC1 || given.cols != SwitchedLrDescriptor::kValues ||
      static_cast<std::size_t>(given.rows) != view.lines.size()) {
    throw std::invalid_argument(who + " needs a CV_32FC1 row of " + std::to_string(SwitchedLrDescriptor::kValues) +
                                " values per line");
  }
}

/// @brief Describe the lines that have a candidate; the rows of the others stay 0.
template <class G, class I>
cv::Mat describe_on_cpu(const LineImages& images,
                        const Lines& lines,
                        const std::vector<int>& counts,
                        const LrSpec& spec) {
  detail::LrCreator<G, I> creator({{"gx", images.gx}, {"gy", images.gy}, {"img", images.img}}, spec.pos, spec.step_dir,
                                  spec.lstep);
  cv::Mat descriptors = cv::Mat::zeros(static_cast<int>(lines.size()), SwitchedLrDescriptor::kValues, CV_32FC1);
  for (int i = 0; i != descriptors.rows; ++i) {
    const auto line = static_cast<std::size_t>(i);
    if (counts[line] == 0) continue;
    cv::Mat row = descriptors.row(i);
    creator.create(lines[line], row);
  }
  return descriptors;
}

cv::Mat descriptors_on_cpu(const View& view, const std::vector<int>& counts, const LrSpec& spec) {
  if (view.descriptors != nullptr) return *view.descriptors;
  if (view.images->gx.type() == CV_16SC1) return describe_on_cpu<short, uchar>(*view.images, view.lines, counts, spec);
  return describe_on_cpu<float, float>(*view.images, view.lines, counts, spec);
}

/// @brief The nearest candidate of every line among the pairs a filter kept.
detail::NearestCandidates nearest_on_cpu(const detail::CpuPairs& kept,
                                         const View& first,
                                         const View& second,
                                         const LrSpec& spec) {
  detail::NearestCandidates nearest;
  nearest.of_first.assign(first.lines.size(), detail::kNoCandidate);
  nearest.of_second.assign(second.lines.size(), detail::kNoCandidate);
  if (kept.pairs.empty()) return nearest;

  const cv::Mat first_descriptors = descriptors_on_cpu(first, kept.first_counts, spec);
  const cv::Mat second_descriptors = descriptors_on_cpu(second, kept.second_counts, spec);
  for (const DescriptorMatch<float>& pair : kept.pairs) {
    const float distance =
        detail::lr_distance(first_descriptors.ptr<float>(pair.queryIdx), second_descriptors.ptr<float>(pair.matchIdx));
    if (!detail::is_ranked(distance)) continue;
    detail::CandidateKey& of_first = nearest.of_first[static_cast<std::size_t>(pair.queryIdx)];
    detail::CandidateKey& of_second = nearest.of_second[static_cast<std::size_t>(pair.matchIdx)];
    of_first = std::min(of_first, detail::candidate_key(distance, pair.matchIdx));
    of_second = std::min(of_second, detail::candidate_key(distance, pair.queryIdx));
  }
  return nearest;
}

/// @brief The pairs whose lines are each other's nearest candidates, at a distance of at most `limit`.
LineMatches mutual_matches(const detail::NearestCandidates& nearest, float limit) {
  LineMatches matches;
  for (std::size_t i = 0; i != nearest.of_first.size(); ++i) {
    const detail::CandidateKey key = nearest.of_first[i];
    if (key == detail::kNoCandidate) continue;
    const int match = detail::key_index(key);
    const float distance = detail::key_distance(key);
    // The other line has a candidate, since this one is.
    if (detail::key_index(nearest.of_second[static_cast<std::size_t>(match)]) != static_cast<int>(i)) continue;
    if (distance <= limit) matches.emplace_back(static_cast<int>(i), match, distance);
  }
  return matches;
}

/// @brief The mean distance the lines of the second set have from their nearest candidates, over those that have one.
float mean_distance(const detail::NearestCandidates& nearest) {
  float sum = 0;
  std::size_t count = 0;
  for (const detail::CandidateKey key : nearest.of_second) {
    if (key == detail::kNoCandidate) continue;
    sum += detail::key_distance(key);
    ++count;
  }
  return count == 0 ? 0.0F : sum / static_cast<float>(count);
}

#if defined(LSFM_WITH_CUDA)

/// @brief What writes the descriptors of a view to a device, from its images or from the given ones.
detail::DescriptorWriter descriptor_writer(const View& view, const LrSpec& spec) {
  return [&view, &spec](std::pmr::memory_resource& memory, float* target) {
    if (view.descriptors != nullptr) {
      const cv::Mat values = view.descriptors->isContinuous() ? *view.descriptors : view.descriptors->clone();
      detail::upload_descriptors(values.ptr<float>(), values.total(), target);
      return;
    }
    const cv::Mat& gx = view.images->gx;
    const cv::Mat& gy = view.images->gy;
    const cv::Mat& img = view.images->img;
    const std::vector<detail::LrRegion> regions = detail::lr_regions(view.lines, spec);
    if (gx.type() == CV_16SC1) {
      detail::lr_descriptors_to_device(detail::lr_images<short, uchar>(gx, gy, img), regions, memory, target);
    } else {
      detail::lr_descriptors_to_device(detail::lr_images<float, float>(gx, gy, img), regions, memory, target);
    }
  };
}

#endif

}  // namespace

std::string stereo_matcher_operation() { return "match.stereo"; }

std::string motion_matcher_operation() { return "match.motion"; }

struct SwitchedStereoLineMatcher::Impl : detail::SwitchedCall {
  StereoMatcherSpec spec;

  Impl(const StereoMatcherSpec& s, const BackendPolicy& p, const BackendContext& c)
      : SwitchedCall(p, c, kNothingYet), spec(s) {
    detail::check_spec(kStereo, spec.filter);
    detail::check_lr_spec(kStereo, spec.descriptor);
    if (!std::isfinite(spec.max_distance) || spec.max_distance < 0) {
      throw std::invalid_argument(std::string(kStereo) + " needs a finite max_distance of at least 0");
    }
  }

  LineMatches join(const detail::NearestCandidates& nearest) const {
    return mutual_matches(nearest, spec.max_distance > 0 ? spec.max_distance : std::numeric_limits<float>::infinity());
  }

  const LineMatches& match(const View& left, const View& right) {
    check_view(std::string(kStereo) + "'s left side", left, spec.descriptor);
    check_view(std::string(kStereo) + "'s right side", right, spec.descriptor);
    detail::check_stereo_lines(left.lines, "left");
    detail::check_stereo_lines(right.lines, "right");
    const auto on_cpu = [&] {
      const detail::CpuPairs kept = detail::stereo_pairs_on_cpu(left.lines, right.lines, spec.filter);
      return join(nearest_on_cpu(kept, left, right, spec.descriptor));
    };
    const auto on_device = [&]() -> std::optional<LineMatches> {
#if defined(LSFM_WITH_CUDA)
      const detail::StereoLimits limits{spec.filter.max_disparity, spec.filter.angle_th};
      return join(detail::nearest_on_device(detail::stereo_lines(left.lines, spec.filter),
                                            detail::stereo_lines(right.lines, spec.filter), limits,
                                            descriptor_writer(left, spec.descriptor),
                                            descriptor_writer(right, spec.descriptor), device_memory(), policy.device));
#else
      return std::nullopt;
#endif
    };
    return run(stereo_matcher_operation(), left.lines.size(), right.lines.size(), on_cpu, on_device, kNoDevicePath);
  }
};

SwitchedStereoLineMatcher::SwitchedStereoLineMatcher(const StereoMatcherSpec& spec, const BackendPolicy& policy)
    : SwitchedStereoLineMatcher(spec, policy, BackendContext::detect(policy)) {}

SwitchedStereoLineMatcher::SwitchedStereoLineMatcher(const StereoMatcherSpec& spec,
                                                     const BackendPolicy& policy,
                                                     const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedStereoLineMatcher::~SwitchedStereoLineMatcher() = default;

const LineMatches& SwitchedStereoLineMatcher::match(const LineImages& left_images,
                                                    const Lines& left,
                                                    const LineImages& right_images,
                                                    const Lines& right) {
  return impl_->match({left, &left_images}, {right, &right_images});
}

const LineMatches& SwitchedStereoLineMatcher::match_descriptors(const cv::Mat& left_descriptors,
                                                                const Lines& left,
                                                                const cv::Mat& right_descriptors,
                                                                const Lines& right) {
  return impl_->match({left, nullptr, &left_descriptors}, {right, nullptr, &right_descriptors});
}

const LineMatches& SwitchedStereoLineMatcher::matches() const { return impl_->pairs; }

Backend SwitchedStereoLineMatcher::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedStereoLineMatcher::choice() const { return impl_->choice; }

const StereoMatcherSpec& SwitchedStereoLineMatcher::spec() const { return impl_->spec; }

struct SwitchedMotionLineMatcher::Impl : detail::SwitchedCall {
  MotionMatcherSpec spec;

  Impl(const MotionMatcherSpec& s, const BackendPolicy& p, const BackendContext& c)
      : SwitchedCall(p, c, kNothingYet), spec(s) {
    detail::check_spec(kMotion, spec.filter);
    detail::check_lr_spec(kMotion, spec.descriptor);
  }

  static LineMatches join(const detail::NearestCandidates& nearest) {
    return mutual_matches(nearest, mean_distance(nearest));
  }

  const LineMatches& match(const View& current, const View& previous, const Vec2f& movement) {
    check_view(std::string(kMotion) + "'s new frame", current, spec.descriptor);
    check_view(std::string(kMotion) + "'s previous frame", previous, spec.descriptor);
    detail::check_current_lines(current.lines, spec.filter);
    // Refuses the moved lines MotionLineFilter stops at, so the CPU path needs the call as well.
    [[maybe_unused]] const std::vector<detail::MotionLine> moved =
        detail::previous_motion_lines(previous.lines, movement, spec.filter);
    const auto on_cpu = [&] {
      const detail::CpuPairs kept = detail::motion_pairs_on_cpu(current.lines, previous.lines, movement, spec.filter);
      return join(nearest_on_cpu(kept, current, previous, spec.descriptor));
    };
    const auto on_device = [&]() -> std::optional<LineMatches> {
#if defined(LSFM_WITH_CUDA)
      const detail::MotionLimits limits{spec.filter.angle_th, spec.filter.max_distance};
      return join(detail::nearest_on_device(detail::current_motion_lines(current.lines, spec.filter), moved, limits,
                                            descriptor_writer(current, spec.descriptor),
                                            descriptor_writer(previous, spec.descriptor), device_memory(),
                                            policy.device));
#else
      return std::nullopt;
#endif
    };
    return run(motion_matcher_operation(), current.lines.size(), previous.lines.size(), on_cpu, on_device,
               kNoDevicePath);
  }
};

SwitchedMotionLineMatcher::SwitchedMotionLineMatcher(const MotionMatcherSpec& spec, const BackendPolicy& policy)
    : SwitchedMotionLineMatcher(spec, policy, BackendContext::detect(policy)) {}

SwitchedMotionLineMatcher::SwitchedMotionLineMatcher(const MotionMatcherSpec& spec,
                                                     const BackendPolicy& policy,
                                                     const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedMotionLineMatcher::~SwitchedMotionLineMatcher() = default;

const LineMatches& SwitchedMotionLineMatcher::match(const LineImages& current_images,
                                                    const Lines& current,
                                                    const LineImages& previous_images,
                                                    const Lines& previous,
                                                    const Vec2f& movement) {
  return impl_->match({current, &current_images}, {previous, &previous_images}, movement);
}

const LineMatches& SwitchedMotionLineMatcher::match_descriptors(const cv::Mat& current_descriptors,
                                                                const Lines& current,
                                                                const cv::Mat& previous_descriptors,
                                                                const Lines& previous,
                                                                const Vec2f& movement) {
  return impl_->match({current, nullptr, &current_descriptors}, {previous, nullptr, &previous_descriptors}, movement);
}

const LineMatches& SwitchedMotionLineMatcher::matches() const { return impl_->pairs; }

Backend SwitchedMotionLineMatcher::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedMotionLineMatcher::choice() const { return impl_->choice; }

const MotionMatcherSpec& SwitchedMotionLineMatcher::spec() const { return impl_->spec; }

}  // namespace lsfm
