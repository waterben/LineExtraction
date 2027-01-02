//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include "lr_inputs.hpp"
#include "lr_kernel.hpp"
#include <gpu/device_memory_pool.hpp>
#include <gpu/lr_descriptor.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

namespace lsfm {

namespace {

constexpr const char* kWho = "SwitchedLrDescriptor";

/// @brief Describe the lines with `FdcGenericLR` from gradients of element type `G` and an image of element type `I`.
template <class G, class I>
cv::Mat describe_on_cpu(const cv::Mat& gx,
                        const cv::Mat& gy,
                        const cv::Mat& img,
                        const std::vector<LineSegment2f>& lines,
                        const LrSpec& spec) {
  detail::LrCreator<G, I> creator({{"gx", gx}, {"gy", gy}, {"img", img}}, spec.pos, spec.step_dir, spec.lstep);
  // A matrix of its own each call: createMat writes into one of a fitting size, which a caller may still hold.
  cv::Mat descriptors;
  creator.createMat(lines, descriptors);
  return descriptors;
}

#if defined(LSFM_WITH_CUDA)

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
  cv::Mat sums(static_cast<int>(lines.size()), SwitchedLrDescriptor::kValues, CV_32FC1);
  detail::lr_row_sums_on_device(detail::lr_images<G, I>(gx, gy, img), detail::lr_regions(lines, spec), memory, device,
                                sums.ptr<float>());

  cv::Mat descriptors(sums.size(), CV_32FC1);
  for (int i = 0; i != sums.rows; ++i) {
    const detail::GradImgRows<float> rows = detail::lr_rows(lines[static_cast<std::size_t>(i)], spec, true);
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
  return static_cast<std::uint64_t>(detail::lr_rows(line, spec, true).steps()) * detail::kLrRows;
}

struct SwitchedLrDescriptor::Impl {
  LrSpec spec;
  BackendPolicy policy;
  BackendContext context;
  std::unique_ptr<DeviceMemoryPool> memory{};
  BackendChoice choice{};
  cv::Mat descriptors{};

  Impl(const LrSpec& s, const BackendPolicy& p, const BackendContext& c) : spec(s), policy(p), context(c) {
    detail::check_lr_spec(kWho, spec);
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
  detail::check_lr_inputs(kWho, gx, gy, img, lines, impl.spec);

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
