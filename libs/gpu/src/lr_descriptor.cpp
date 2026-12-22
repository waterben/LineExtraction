//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "line_reach.hpp"
#include "lr_kernel.hpp"
#include <gpu/device_memory_pool.hpp>
#include <gpu/lr_descriptor.hpp>
#include <lfd/LRDescriptor.hpp>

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

// The rows of one side of a line and their distance: the defaults of GchGradImgInterpolate's `size` and `step`.
constexpr unsigned int kSideWidth = 3;
constexpr unsigned int kRowDistance = 2;
constexpr int kSideRows = 2;

/// @brief The most positions of a row: one after the other they stay whole numbers of a `float`, and a row's count an
/// `int`.
constexpr double kMaxSteps = 16777216.0;  // 2^24

/// @brief The helper of `lib_lfd` for gradients of element type `G` and an image of element type `I`.
template <class G, class I>
using Helper = GchGradImgInterpolate<float,
                                     kSideWidth,
                                     kRowDistance,
                                     RotationAlign<float>,
                                     FastRoundNearestInterpolator<float, G>,
                                     FastRoundNearestInterpolator<float, I>>;

static_assert(Helper<short, uchar>::numBands == kSideRows);
static_assert(2 * Helper<short, uchar>::dscSize == SwitchedLrDescriptor::kValues);

/// @brief The rows of the left side of a line, or of its right side.
detail::GradImgRows<float> rows_of(const LineSegment2f& line, const LrSpec& spec, bool left) {
  return {line,      kSideRows, kRowDistance, left ? spec.pos : -spec.pos, left ? spec.step_dir : -spec.step_dir,
          spec.lstep};
}

std::string size_text(const cv::Mat& m) { return std::to_string(m.cols) + "x" + std::to_string(m.rows); }

/// @brief Refuse images the descriptor cannot read.
void check_images(const cv::Mat& gx, const cv::Mat& gy, const cv::Mat& img, bool has_lines) {
  if (!has_lines && gx.empty() && gy.empty() && img.empty()) return;
  const bool integers = gx.type() == CV_16SC1 && gy.type() == CV_16SC1 && img.type() == CV_8UC1;
  const bool floats = gx.type() == CV_32FC1 && gy.type() == CV_32FC1 && img.type() == CV_32FC1;
  if (gx.dims != 2 || gy.dims != 2 || img.dims != 2 || (!integers && !floats)) {
    throw std::invalid_argument(
        "SwitchedLrDescriptor needs three 2-D images: two CV_16SC1 gradients and a CV_8UC1 image, or all CV_32FC1");
  }
  if (gx.size() != gy.size() || gx.size() != img.size()) {
    throw std::invalid_argument("SwitchedLrDescriptor got gradients of " + size_text(gx) + " and " + size_text(gy) +
                                " pixels and an image of " + size_text(img));
  }
  if (has_lines && gx.empty()) throw std::invalid_argument("SwitchedLrDescriptor got lines and empty images");
}

/// @brief Refuse a line whose sampled positions are not all defined.
void check_line(const LineSegment2f& line, const LrSpec& spec, std::size_t index) {
  // The farther row of a side, and the half pixel a line counts longer where it is shorter than one.
  const double margin = std::abs(static_cast<double>(spec.pos)) +
                        std::abs(static_cast<double>(spec.step_dir)) * kRowDistance * (kSideRows - 1) + 0.5;
  detail::check_line_reach("SwitchedLrDescriptor", line, index, margin);
  const double length = std::max(1.0, std::floor(static_cast<double>(line.length())));
  if (!(length / static_cast<double>(spec.lstep) <= kMaxSteps)) {
    throw std::invalid_argument("SwitchedLrDescriptor got line " + std::to_string(index) +
                                " with more than 2^24 steps of " + std::to_string(spec.lstep) + " pixels");
  }
}

/// @brief Describe the lines with `FdcGenericLR` from gradients of element type `G` and an image of element type `I`.
template <class G, class I>
cv::Mat describe_on_cpu(const cv::Mat& gx,
                        const cv::Mat& gy,
                        const cv::Mat& img,
                        const std::vector<LineSegment2f>& lines,
                        const LrSpec& spec) {
  FdcGenericLR<float, LineSegment<float>, Helper<G, I>> creator({{"gx", gx}, {"gy", gy}, {"img", img}}, spec.pos,
                                                                spec.step_dir, spec.lstep);
  // A matrix of its own each call: createMat writes into one of a fitting size, which a caller may still hold.
  cv::Mat descriptors;
  creator.createMat(lines, descriptors);
  return descriptors;
}

#if defined(LSFM_WITH_CUDA)

static_assert(detail::GradImgRows<float>::kValuesPerRow == detail::kLrSumsPerRow);
static_assert(2 * kSideRows == detail::kLrRows);

/// @brief Sum the rows on the device from gradients of element type `G` and an image of element type `I`, and make the
/// descriptors on the host.
template <class G, class I>
cv::Mat describe_on_device(const cv::Mat& gx,
                           const cv::Mat& gy,
                           const cv::Mat& img,
                           const std::vector<LineSegment2f>& lines,
                           const LrSpec& spec,
                           DeviceMemoryPool& memory,
                           int device) {
  std::vector<detail::LrRegion> regions;
  regions.reserve(lines.size());
  for (const LineSegment2f& line : lines) {
    detail::LrRegion region;
    int row = 0;
    for (const bool left : {true, false}) {
      const detail::GradImgRows<float> rows = rows_of(line, spec, left);
      Vec2f first = rows.first();
      for (int i = 0; i != kSideRows; ++i, ++row) {
        region.x[row] = getX(first);
        region.y[row] = getY(first);
        first += rows.across();
      }
      region.along_x = getX(rows.along());
      region.along_y = getY(rows.along());
      region.steps = rows.steps();
    }
    region.normal_x = line.normalX();
    region.normal_y = line.normalY();
    regions.push_back(region);
  }
  const detail::LrImages<G, I> images{
      {gx.ptr<G>(), gx.step[0]}, {gy.ptr<G>(), gy.step[0]}, {img.ptr<I>(), img.step[0]}, gx.rows, gx.cols};
  cv::Mat sums(static_cast<int>(lines.size()), SwitchedLrDescriptor::kValues, CV_32FC1);
  detail::lr_row_sums_on_device(images, regions, memory, device, sums.ptr<float>());

  cv::Mat descriptors(sums.size(), CV_32FC1);
  for (int i = 0; i != sums.rows; ++i) {
    const detail::GradImgRows<float> rows = rows_of(lines[static_cast<std::size_t>(i)], spec, true);
    for (int value = 0; value != sums.cols; value += detail::kLrSumsPerRow) {
      rows.values(sums.ptr<float>(i) + value, descriptors.ptr<float>(i) + value);
    }
  }
  return descriptors;
}

#endif

}  // namespace

std::string lr_operation() { return "lr.grad_img"; }

std::uint64_t lr_sampled_positions(const LineSegment2f& line, const LrSpec& spec) {
  return static_cast<std::uint64_t>(rows_of(line, spec, true).steps()) * 2 * kSideRows;
}

struct SwitchedLrDescriptor::Impl {
  LrSpec spec;
  BackendPolicy policy;
  BackendContext context;
  std::unique_ptr<DeviceMemoryPool> memory{};
  BackendChoice choice{};
  cv::Mat descriptors{};

  Impl(const LrSpec& s, const BackendPolicy& p, const BackendContext& c) : spec(s), policy(p), context(c) {
    if (!std::isfinite(spec.pos) || !std::isfinite(spec.step_dir)) {
      throw std::invalid_argument("SwitchedLrDescriptor needs a finite pos and step_dir");
    }
    if (!std::isfinite(spec.lstep) || spec.lstep <= 0) {
      throw std::invalid_argument("SwitchedLrDescriptor needs a finite lstep above 0, got " +
                                  std::to_string(spec.lstep));
    }
    choice.reason = "nothing described yet";
  }

  /// @brief The descriptors from the policy's device, or nothing in a build without CUDA.
  std::optional<cv::Mat> on_device([[maybe_unused]] const cv::Mat& gx,
                                   [[maybe_unused]] const cv::Mat& gy,
                                   [[maybe_unused]] const cv::Mat& img,
                                   [[maybe_unused]] const std::vector<LineSegment2f>& lines) {
#if defined(LSFM_WITH_CUDA)
    // The pool keeps the device memory between calls, so a loop over frames allocates only until its
    // blocks have grown to the largest image and number of lines.
    if (!memory) memory = std::make_unique<DeviceMemoryPool>(cuda_memory(policy.device));
    if (gx.type() == CV_16SC1) {
      return describe_on_device<short, uchar>(gx, gy, img, lines, spec, *memory, policy.device);
    }
    return describe_on_device<float, float>(gx, gy, img, lines, spec, *memory, policy.device);
#else
    return std::nullopt;
#endif
  }
};

SwitchedLrDescriptor::SwitchedLrDescriptor(const LrSpec& spec, const BackendPolicy& policy)
    : SwitchedLrDescriptor(spec, policy, BackendContext::detect(policy)) {}

SwitchedLrDescriptor::SwitchedLrDescriptor(const LrSpec& spec,
                                           const BackendPolicy& policy,
                                           const BackendContext& context)
    : impl_(std::make_unique<Impl>(spec, policy, context)) {}

SwitchedLrDescriptor::~SwitchedLrDescriptor() = default;

const cv::Mat& SwitchedLrDescriptor::describe(const cv::Mat& gx,
                                              const cv::Mat& gy,
                                              const cv::Mat& img,
                                              const std::vector<LineSegment2f>& lines) {
  Impl& impl = *impl_;
  check_images(gx, gy, img, !lines.empty());
  for (std::size_t i = 0; i != lines.size(); ++i) check_line(lines[i], impl.spec, i);

  std::uint64_t positions = 0;
  for (const LineSegment2f& line : lines) positions += lr_sampled_positions(line, impl.spec);
  BackendChoice choice;
  if (positions == 0) {
    choice =
        BackendChoice{Backend::kCpu, "there is no position to sample: no line's length in whole pixels reaches lstep"};
  } else {
    Workload work;
    work.operation = lr_operation();
    work.pixels = positions;
    choice = choose_backend(impl.policy, work, impl.context);
  }

  if (choice.backend == Backend::kCuda) {
    try {
      if (std::optional<cv::Mat> descriptors = impl.on_device(gx, gy, img, lines)) {
        impl.descriptors = std::move(*descriptors);
        impl.choice = std::move(choice);
        return impl.descriptors;
      }
      choice = BackendChoice{Backend::kCpu, "this build has no CUDA left-right descriptor"};
    } catch (const std::exception& e) {
      // A device error leaves no half-written result behind: the call runs on the CPU and says why.
      impl.memory.reset();
      choice = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
    }
  }

  cv::Mat descriptors;
  if (lines.empty()) {
    descriptors.create(0, kValues, CV_32FC1);
  } else if (gx.type() == CV_16SC1) {
    descriptors = describe_on_cpu<short, uchar>(gx, gy, img, lines, impl.spec);
  } else {
    descriptors = describe_on_cpu<float, float>(gx, gy, img, lines, impl.spec);
  }
  impl.descriptors = std::move(descriptors);
  impl.choice = std::move(choice);
  return impl.descriptors;
}

const cv::Mat& SwitchedLrDescriptor::descriptors() const { return impl_->descriptors; }

Backend SwitchedLrDescriptor::backend() const { return impl_->choice.backend; }

const BackendChoice& SwitchedLrDescriptor::choice() const { return impl_->choice; }

const LrSpec& SwitchedLrDescriptor::spec() const { return impl_->spec; }

}  // namespace lsfm
