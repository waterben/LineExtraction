//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "cpu_pairs.hpp"
#include "pair_kernel.hpp"
#include "switched_call.hpp"
#include <gpu/detail/kept_pairs.hpp>
#include <gpu/detail/line_pair_inputs.hpp>
#include <gpu/detail/pair_words.hpp>
#include <gpu/line_filter.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

namespace lsfm {

namespace {

constexpr const char* kNothingYet = "nothing filtered yet";
constexpr const char* kNoDevicePath = "this build has no CUDA line filter";

/// @brief The pairs a filter of `lib_lfd` made, which come first line by first line, with each line's sorted.
///
/// The result is a list of its own, since the filter reserves room for a tenth of all pairs.
LinePairs sorted_rows(const LinePairs& pairs) {
  LinePairs sorted(pairs.begin(), pairs.end());
  for (auto row = sorted.begin(); row != sorted.end();) {
    const auto end = std::find_if(row, sorted.end(), [first = row->queryIdx](const DescriptorMatch<float>& pair) {
      return pair.queryIdx != first;
    });
    std::sort(row, end,
              [](const DescriptorMatch<float>& a, const DescriptorMatch<float>& b) { return a.matchIdx < b.matchIdx; });
    row = end;
  }
  return sorted;
}

#if defined(LSFM_WITH_CUDA)

/// @brief The pairs a device keeps, read from its bits.
/// @param pairs The pairs of the last call, whose memory the new ones take.
template <class Line, class Limits>
LinePairs pairs_from_device(const std::vector<Line>& first,
                            const std::vector<Line>& second,
                            const Limits& limits,
                            DeviceMemoryPool& memory,
                            int device,
                            LinePairs pairs) {
  const std::size_t row_words = detail::words_per_line(second.size());
  int line = 0;
  std::size_t end = 0;
  const auto read = [&](const std::uint64_t* words, std::size_t lines) {
    end = detail::write_kept_pairs(words, lines, row_words, line, end, pairs);
    line += static_cast<int>(lines);
  };
  detail::pairs_on_device(first, second, limits, memory, device, read);
  pairs.resize(end);
  return pairs;
}

#endif

}  // namespace

std::string stereo_filter_operation() { return "filter.stereo"; }

std::string motion_filter_operation() { return "filter.motion"; }

struct SwitchedStereoLineFilter::Impl : detail::SwitchedCall {
  StereoFilterSpec spec;

  Impl(const StereoFilterSpec& s, const BackendPolicy& p, const BackendContext& c)
      : SwitchedCall(p, c, kNothingYet), spec(s) {
    detail::check_spec("SwitchedStereoLineFilter", spec);
  }
};

SwitchedStereoLineFilter::SwitchedStereoLineFilter(const StereoFilterSpec& spec, const BackendPolicy& policy)
    : SwitchedStereoLineFilter(spec, policy, BackendContext::detect(policy)) {}

SwitchedStereoLineFilter::SwitchedStereoLineFilter(const StereoFilterSpec& spec,
                                                   const BackendPolicy& policy,
                                                   const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedStereoLineFilter::~SwitchedStereoLineFilter() = default;

const LinePairs& SwitchedStereoLineFilter::candidates(const std::vector<LineSegment2f>& left,
                                                      const std::vector<LineSegment2f>& right) {
  Impl& impl = *impl_;
  detail::check_stereo_lines(left, "left");
  detail::check_stereo_lines(right, "right");
  const auto on_cpu = [&] { return sorted_rows(detail::stereo_pairs_on_cpu(left, right, impl.spec).pairs); };
  const auto on_device = [&]() -> std::optional<LinePairs> {
#if defined(LSFM_WITH_CUDA)
    const detail::StereoLimits limits{impl.spec.max_disparity, impl.spec.angle_th};
    return pairs_from_device(detail::stereo_lines(left, impl.spec), detail::stereo_lines(right, impl.spec), limits,
                             impl.device_memory(), impl.policy.device, std::move(impl.pairs));
#else
    return std::nullopt;
#endif
  };
  return impl.run(stereo_filter_operation(), left.size(), right.size(), on_cpu, on_device, kNoDevicePath);
}

const LinePairs& SwitchedStereoLineFilter::pairs() const { return impl_->pairs; }

Backend SwitchedStereoLineFilter::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedStereoLineFilter::choice() const { return impl_->choice; }

const StereoFilterSpec& SwitchedStereoLineFilter::spec() const { return impl_->spec; }

struct SwitchedMotionLineFilter::Impl : detail::SwitchedCall {
  MotionFilterSpec spec;

  Impl(const MotionFilterSpec& s, const BackendPolicy& p, const BackendContext& c)
      : SwitchedCall(p, c, kNothingYet), spec(s) {
    detail::check_spec("SwitchedMotionLineFilter", spec);
  }
};

SwitchedMotionLineFilter::SwitchedMotionLineFilter(const MotionFilterSpec& spec, const BackendPolicy& policy)
    : SwitchedMotionLineFilter(spec, policy, BackendContext::detect(policy)) {}

SwitchedMotionLineFilter::SwitchedMotionLineFilter(const MotionFilterSpec& spec,
                                                   const BackendPolicy& policy,
                                                   const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedMotionLineFilter::~SwitchedMotionLineFilter() = default;

const LinePairs& SwitchedMotionLineFilter::candidates(const std::vector<LineSegment2f>& current,
                                                      const std::vector<LineSegment2f>& previous,
                                                      const Vec2f& movement) {
  Impl& impl = *impl_;
  detail::check_motion_lines(current, previous, movement);
  const auto on_cpu = [&] {
    return sorted_rows(detail::motion_pairs_on_cpu(current, previous, movement, impl.spec).pairs);
  };
  const auto on_device = [&]() -> std::optional<LinePairs> {
#if defined(LSFM_WITH_CUDA)
    const detail::MotionLimits limits{impl.spec.angle_th, impl.spec.max_distance};
    return pairs_from_device(detail::current_motion_lines(current, impl.spec),
                             detail::previous_motion_lines(previous, movement, impl.spec), limits, impl.device_memory(),
                             impl.policy.device, std::move(impl.pairs));
#else
    return std::nullopt;
#endif
  };
  return impl.run(motion_filter_operation(), current.size(), previous.size(), on_cpu, on_device, kNoDevicePath);
}

const LinePairs& SwitchedMotionLineFilter::pairs() const { return impl_->pairs; }

Backend SwitchedMotionLineFilter::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedMotionLineFilter::choice() const { return impl_->choice; }

const MotionFilterSpec& SwitchedMotionLineFilter::spec() const { return impl_->spec; }

}  // namespace lsfm
