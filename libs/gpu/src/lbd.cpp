//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "lbd_kernel.hpp"
#include <gpu/device_memory_pool.hpp>
#include <gpu/lbd.hpp>
#include <lfd/FeatureDescriptorLBD.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace lsfm {

namespace {

/// @brief The largest distance from the origin a line's region may reach, in x and in y: 2^24, up to which a `float`
/// holds every whole number.
constexpr double kReachLimit = 16777216.0;

/// @brief Refuse gradient images the descriptor cannot read.
void check_images(const cv::Mat& dx, const cv::Mat& dy, bool has_lines) {
  if (!has_lines && dx.empty() && dy.empty()) return;
  if (dx.dims != 2 || dy.dims != 2 || (dx.type() != CV_16SC1 && dx.type() != CV_32FC1) || dy.type() != dx.type()) {
    throw std::invalid_argument("SwitchedLbd needs two 2-D gradient images, both CV_16SC1 or both CV_32FC1");
  }
  if (dx.size() != dy.size()) {
    throw std::invalid_argument("SwitchedLbd got gradient images of " + std::to_string(dx.cols) + "x" +
                                std::to_string(dx.rows) + " and " + std::to_string(dy.cols) + "x" +
                                std::to_string(dy.rows) + " pixels");
  }
  if (has_lines && dx.empty()) {
    throw std::invalid_argument("SwitchedLbd got lines and empty gradient images");
  }
}

/// @brief Refuse a line whose sampled positions are not all defined.
void check_line(const LineSegment2f& line, const LbdSpec& spec, std::size_t index) {
  const float values[] = {line.normalX(), line.normalY(), line.originDist(), line.start(), line.end()};
  if (!std::all_of(std::begin(values), std::end(values), [](float value) { return std::isfinite(value); })) {
    throw std::invalid_argument("SwitchedLbd got line " + std::to_string(index) + " that is not finite");
  }
  // A normal longer than one stretches the steps along the region by as much.
  const double scale =
      std::max({1.0, std::abs(static_cast<double>(line.normalX())), std::abs(static_cast<double>(line.normalY()))});
  const double half_extent = scale *
                             (std::abs(static_cast<double>(line.end()) - static_cast<double>(line.start())) +
                              static_cast<double>(spec.bands * spec.band_width)) /
                             2.0;
  const Vec2f center = line.centerPoint();
  const double reach_x = std::abs(static_cast<double>(getX(center))) + half_extent;
  const double reach_y = std::abs(static_cast<double>(getY(center))) + half_extent;
  // Not `reach > limit`, which is false for a value that is not a number.
  if (!(reach_x <= kReachLimit && reach_y <= kReachLimit)) {
    throw std::invalid_argument("SwitchedLbd got line " + std::to_string(index) +
                                " whose region reaches beyond 2^24 pixels from the origin");
  }
}

/// @brief The number of pixels the descriptors of the lines sample.
std::uint64_t sampled_pixels(const std::vector<LineSegment2f>& lines, const LbdSpec& spec) {
  const auto rows = static_cast<std::uint64_t>(spec.bands) * static_cast<std::uint64_t>(spec.band_width);
  std::uint64_t pixels = 0;
  for (const LineSegment2f& line : lines) {
    pixels += static_cast<std::uint64_t>(static_cast<int>(line.length())) * rows;
  }
  return pixels;
}

/// @brief Describe the lines with `FdcLBD` from gradient images of element type `MT`.
template <class MT>
cv::Mat describe_on_cpu(const cv::Mat& dx,
                        const cv::Mat& dy,
                        const std::vector<LineSegment2f>& lines,
                        const LbdSpec& spec) {
  FdcLBD<float, LineSegment<float>, MT> creator(dx, dy, static_cast<ushort>(spec.bands),
                                                static_cast<ushort>(spec.band_width));
  // A matrix of its own each call: createMat writes into one of a fitting size, which a caller may still hold.
  cv::Mat descriptors;
  creator.createMat(lines, descriptors);
  return descriptors;
}

#if defined(LSFM_WITH_CUDA)

/// @brief Sum the bands on the device from gradient images of element type `MT` and make the descriptors on the host.
template <class MT>
cv::Mat describe_on_device(const cv::Mat& dx,
                           const cv::Mat& dy,
                           const std::vector<LineSegment2f>& lines,
                           const LbdSpec& spec,
                           DeviceMemoryPool& memory,
                           int device) {
  const detail::LbdBands<float> bands(spec.bands, spec.band_width);
  std::vector<detail::LbdRegion> regions;
  regions.reserve(lines.size());
  for (const LineSegment2f& line : lines) {
    const int length = static_cast<int>(line.length());
    const Vec2f first = bands.first_sample(line, length);
    regions.push_back({getX(first), getY(first), line.normalX(), line.normalY(), length});
  }
  const detail::HostGradient<MT> gradient{{dx.ptr<MT>(), dx.step[0]}, {dy.ptr<MT>(), dy.step[0]}, dx.rows, dx.cols};
  const detail::LbdWeights weights{spec.bands, spec.band_width, bands.local_weights().data(),
                                   bands.global_weights().data()};
  cv::Mat sums(static_cast<int>(lines.size()), bands.size(), CV_32FC1);
  detail::lbd_band_sums_on_device(gradient, regions, weights, memory, device, sums.ptr<float>());

  cv::Mat descriptors(sums.size(), CV_32FC1);
  for (int row = 0; row != sums.rows; ++row) bands.descriptor(sums.ptr<float>(row), descriptors.ptr<float>(row));
  return descriptors;
}

#endif

}  // namespace

std::string lbd_operation(const LbdSpec& spec) {
  return "lbd." + std::to_string(spec.bands) + "x" + std::to_string(spec.band_width);
}

struct SwitchedLbd::Impl {
  LbdSpec spec;
  BackendPolicy policy;
  BackendContext context;
  std::unique_ptr<DeviceMemoryPool> memory{};
  BackendChoice choice{};
  cv::Mat descriptors{};

  Impl(const LbdSpec& s, const BackendPolicy& p, const BackendContext& c) : spec(s), policy(p), context(c) {
    if (spec.bands < 1 || spec.bands > 100) {
      throw std::invalid_argument("SwitchedLbd needs 1 to 100 bands, got " + std::to_string(spec.bands));
    }
    if (spec.band_width < 1 || spec.band_width > 100) {
      throw std::invalid_argument("SwitchedLbd needs a band width of 1 to 100, got " + std::to_string(spec.band_width));
    }
    choice.reason = "nothing described yet";
  }

  /// @brief The descriptors from the policy's device, or nothing in a build without CUDA.
  std::optional<cv::Mat> on_device([[maybe_unused]] const cv::Mat& dx,
                                   [[maybe_unused]] const cv::Mat& dy,
                                   [[maybe_unused]] const std::vector<LineSegment2f>& lines) {
#if defined(LSFM_WITH_CUDA)
    // The pool keeps the device memory between calls, so a loop over frames allocates only until its
    // blocks have grown to the largest image and number of lines.
    if (!memory) memory = std::make_unique<DeviceMemoryPool>(cuda_memory(policy.device));
    if (dx.type() == CV_16SC1) return describe_on_device<short>(dx, dy, lines, spec, *memory, policy.device);
    return describe_on_device<float>(dx, dy, lines, spec, *memory, policy.device);
#else
    return std::nullopt;
#endif
  }
};

SwitchedLbd::SwitchedLbd(const LbdSpec& spec, const BackendPolicy& policy)
    : SwitchedLbd(spec, policy, BackendContext::detect(policy)) {}

SwitchedLbd::SwitchedLbd(const LbdSpec& spec, const BackendPolicy& policy, const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedLbd::~SwitchedLbd() = default;

const cv::Mat& SwitchedLbd::describe(const cv::Mat& dx, const cv::Mat& dy, const std::vector<LineSegment2f>& lines) {
  Impl& impl = *impl_;
  check_images(dx, dy, !lines.empty());
  for (std::size_t i = 0; i != lines.size(); ++i) check_line(lines[i], impl.spec, i);

  const std::uint64_t pixels = sampled_pixels(lines, impl.spec);
  BackendChoice choice;
  if (pixels == 0) {
    choice = BackendChoice{Backend::kCpu, "there is no pixel to sample: no line is one pixel long or longer"};
  } else {
    Workload work;
    work.operation = lbd_operation(impl.spec);
    work.pixels = pixels;
    choice = choose_backend(impl.policy, work, impl.context);
  }

  if (choice.backend == Backend::kCuda) {
    try {
      if (std::optional<cv::Mat> descriptors = impl.on_device(dx, dy, lines)) {
        impl.descriptors = std::move(*descriptors);
        impl.choice = std::move(choice);
        return impl.descriptors;
      }
      choice = BackendChoice{Backend::kCpu, "this build has no CUDA LBD descriptor"};
    } catch (const std::exception& e) {
      // A device error leaves no half-written result behind: the call runs on the CPU and says why.
      impl.memory.reset();
      choice = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
    }
  }

  cv::Mat descriptors;
  if (lines.empty()) {
    descriptors.create(0, impl.spec.bands * detail::LbdBands<float>::kValuesPerBand, CV_32FC1);
  } else if (dx.type() == CV_16SC1) {
    descriptors = describe_on_cpu<short>(dx, dy, lines, impl.spec);
  } else {
    descriptors = describe_on_cpu<float>(dx, dy, lines, impl.spec);
  }
  impl.descriptors = std::move(descriptors);
  impl.choice = std::move(choice);
  return impl.descriptors;
}

const cv::Mat& SwitchedLbd::descriptors() const { return impl_->descriptors; }

Backend SwitchedLbd::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedLbd::choice() const { return impl_->choice; }

const LbdSpec& SwitchedLbd::spec() const { return impl_->spec; }

}  // namespace lsfm
