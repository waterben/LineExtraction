//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "pair_kernel.hpp"
#include <gpu/detail/line_pair_inputs.hpp>
#include <gpu/device_memory_pool.hpp>
#include <gpu/line_filter.hpp>
#include <lfd/MotionLineFilter.hpp>
#include <lfd/StereoLineFilter.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <utility>

namespace lsfm {

namespace {

using Lines = std::vector<LineSegment2f>;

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

/// @brief The pairs a device keeps.
template <class Line, class Limits>
LinePairs pairs_from_device(const std::vector<Line>& first,
                            const std::vector<Line>& second,
                            const Limits& limits,
                            DeviceMemoryPool& memory,
                            int device) {
  const detail::KeptPairs kept = detail::pairs_on_device(first, second, limits, memory, device);
  LinePairs pairs;
  pairs.reserve(kept.partners.size());
  std::size_t next = 0;
  for (std::size_t line = 0; line != kept.counts.size(); ++line) {
    for (int i = 0; i != kept.counts[line]; ++i) pairs.emplace_back(static_cast<int>(line), kept.partners[next++]);
  }
  return pairs;
}

#endif

/// @brief What both filters hold and how both run a call.
struct FilterState {
  BackendPolicy policy;
  BackendContext context;
  std::unique_ptr<DeviceMemoryPool> memory{};
  BackendChoice choice{};
  LinePairs pairs{};

  FilterState(const BackendPolicy& p, const BackendContext& c) : policy(p), context(c) {
    choice.reason = "nothing filtered yet";
  }

  /// @brief Choose the pairs where the policy says, on the CPU where the device fails.
  /// @tparam OnCpu A function that returns the CPU's pairs.
  /// @tparam OnDevice A function that returns the device's pairs, or nothing in a build without CUDA.
  template <class OnCpu, class OnDevice>
  const LinePairs& run(
      const std::string& operation, std::size_t first, std::size_t second, OnCpu on_cpu, OnDevice on_device) {
    BackendChoice chosen;
    if (first == 0 || second == 0) {
      chosen = BackendChoice{Backend::kCpu, "there is no pair of lines"};
    } else {
      Workload work;
      work.operation = operation;
      work.pixels = static_cast<std::uint64_t>(first) * second;
      chosen = choose_backend(policy, work, context);
    }

    if (chosen.backend == Backend::kCuda) {
      try {
        if (std::optional<LinePairs> from_device = on_device()) {
          pairs = std::move(*from_device);
          choice = std::move(chosen);
          return pairs;
        }
        chosen = BackendChoice{Backend::kCpu, "this build has no CUDA line filter"};
      } catch (const std::exception& e) {
        // A device error leaves no half-written result behind: the call runs on the CPU and says why.
        memory.reset();
        chosen = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
      }
    }
    pairs = first == 0 || second == 0 ? LinePairs() : sorted_rows(on_cpu());
    choice = std::move(chosen);
    return pairs;
  }

#if defined(LSFM_WITH_CUDA)
  /// @brief The memory of the policy's device, which stays allocated between calls.
  DeviceMemoryPool& device_memory() {
    if (!memory) memory = std::make_unique<DeviceMemoryPool>(cuda_memory(policy.device));
    return *memory;
  }
#endif
};

}  // namespace

std::string stereo_filter_operation() { return "filter.stereo"; }

std::string motion_filter_operation() { return "filter.motion"; }

struct SwitchedStereoLineFilter::Impl : FilterState {
  StereoFilterSpec spec;

  Impl(const StereoFilterSpec& s, const BackendPolicy& p, const BackendContext& c) : FilterState(p, c), spec(s) {
    if (spec.height < 1) throw std::invalid_argument("SwitchedStereoLineFilter needs an image height of at least 1");
    if (!std::isfinite(spec.max_disparity) || spec.max_disparity < 0) {
      throw std::invalid_argument("SwitchedStereoLineFilter needs a finite max_disparity of at least 0");
    }
    if (!std::isfinite(spec.angle_th) || spec.angle_th <= 0) {
      throw std::invalid_argument("SwitchedStereoLineFilter needs a finite angle_th above 0");
    }
    if (!(spec.min_y_overlap > 0 && spec.min_y_overlap <= 1)) {
      throw std::invalid_argument("SwitchedStereoLineFilter needs a min_y_overlap above 0 and at most 1");
    }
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
  const auto on_cpu = [&] {
    StereoLineFilter<float, Lines> filter(impl.spec.height, impl.spec.max_disparity, impl.spec.angle_th,
                                          impl.spec.min_y_overlap);
    LinePairs pairs;
    // The overload with counts: it bins both sides alike, and the matcher calls it.
    std::vector<int> left_counts;
    std::vector<int> right_counts;
    filter.create(left, right, pairs, left_counts, right_counts);
    return pairs;
  };
  const auto on_device = [&]() -> std::optional<LinePairs> {
#if defined(LSFM_WITH_CUDA)
    const detail::StereoLimits limits{impl.spec.max_disparity, impl.spec.angle_th};
    return pairs_from_device(detail::stereo_lines(left, impl.spec), detail::stereo_lines(right, impl.spec), limits,
                             impl.device_memory(), impl.policy.device);
#else
    return std::nullopt;
#endif
  };
  return impl.run(stereo_filter_operation(), left.size(), right.size(), on_cpu, on_device);
}

const LinePairs& SwitchedStereoLineFilter::pairs() const { return impl_->pairs; }

Backend SwitchedStereoLineFilter::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedStereoLineFilter::choice() const { return impl_->choice; }

const StereoFilterSpec& SwitchedStereoLineFilter::spec() const { return impl_->spec; }

struct SwitchedMotionLineFilter::Impl : FilterState {
  MotionFilterSpec spec;

  Impl(const MotionFilterSpec& s, const BackendPolicy& p, const BackendContext& c) : FilterState(p, c), spec(s) {
    if (spec.width < 1 || spec.height < 1) {
      throw std::invalid_argument("SwitchedMotionLineFilter needs an image size of at least 1x1");
    }
    if (!std::isfinite(spec.angle_th) || spec.angle_th < 0) {
      throw std::invalid_argument("SwitchedMotionLineFilter needs a finite angle_th of at least 0");
    }
    if (!std::isfinite(spec.max_distance) || spec.max_distance < 0) {
      throw std::invalid_argument("SwitchedMotionLineFilter needs a finite max_distance of at least 0");
    }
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
  detail::check_current_lines(current, impl.spec);
  // Refuses the moved lines MotionLineFilter stops at, so the CPU path needs the call as well.
  [[maybe_unused]] const std::vector<detail::MotionLine> moved =
      detail::previous_motion_lines(previous, movement, impl.spec);
  const auto on_cpu = [&] {
    MotionLineFilter<float, Lines> filter(impl.spec.max_distance, impl.spec.angle_th, impl.spec.width,
                                          impl.spec.height);
    LinePairs pairs;
    std::vector<int> current_counts;
    std::vector<int> previous_counts;
    filter.create(current, previous, std::make_pair(getX(movement), getY(movement)), pairs, current_counts,
                  previous_counts);
    return pairs;
  };
  const auto on_device = [&]() -> std::optional<LinePairs> {
#if defined(LSFM_WITH_CUDA)
    const detail::MotionLimits limits{impl.spec.angle_th, impl.spec.max_distance};
    return pairs_from_device(detail::current_motion_lines(current, impl.spec), moved, limits, impl.device_memory(),
                             impl.policy.device);
#else
    return std::nullopt;
#endif
  };
  return impl.run(motion_filter_operation(), current.size(), previous.size(), on_cpu, on_device);
}

const LinePairs& SwitchedMotionLineFilter::pairs() const { return impl_->pairs; }

Backend SwitchedMotionLineFilter::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedMotionLineFilter::choice() const { return impl_->choice; }

const MotionFilterSpec& SwitchedMotionLineFilter::spec() const { return impl_->spec; }

}  // namespace lsfm
