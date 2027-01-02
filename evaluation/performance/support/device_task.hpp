/// @file device_task.hpp
/// @brief The task the GPU benchmarks time an operator with that may run on a CUDA device or fall back to the CPU

#pragma once

#include <eval/cv_performance_task.hpp>
#include <gpu/backend.hpp>
#include <opencv2/core.hpp>

#include <functional>
#include <iostream>
#include <memory>
#include <string>
#include <utility>

namespace lsfm::perf {

/// @brief Times an operator that is made for each image and freed after it: the buffers of all the tasks at once would
/// not fit a GPU at the largest images
///
/// A GPU row holds no time for an image the operator ran on the CPU for; it prints the reason instead.
/// @tparam Op The operator, on the CPU or switched by lib_gpu
template <class Op>
class DeviceTask : public CVPerformanceTaskBase {
 public:
  /// @brief Creates the operator of one image
  using Make = std::function<std::unique_ptr<Op>()>;

  using CVPerformanceTaskBase::run;

  /// @brief Construct a task
  /// @param name The row's name
  /// @param make Creates the operator
  /// @param needs_cuda Whether the row is a GPU time, which is dropped when the operator ran on the CPU
  explicit DeviceTask(const std::string& name, Make make, bool needs_cuda = false)
      : CVPerformanceTaskBase(name), make_(std::move(make)), needs_cuda_(needs_cuda) {}

 protected:
  /// @brief Run the operator on an image and read the results that are part of its time
  /// @param op The operator
  /// @param src The image
  virtual void compute(Op& op, const cv::Mat& src) = 0;

  /// @brief Where the last image ran
  /// @param op The operator
  /// @return The choice; the CPU for an operator without one
  virtual BackendChoice choice(const Op& op) const = 0;

  void run(const std::string& src_name, const cv::Mat& src, int loops, bool verbose_flag) override {
    // An image without a time must not show the time of an earlier image of the same file name
    measures_.erase(src_name);
    op_ = make_();
    fallback_.clear();
    if (needs_cuda_)
      computeChecked(src);  // shows whether the device takes the image, before the CPU runs every loop for nothing
    if (fallback_.empty()) CVPerformanceTaskBase::run(src_name, src, loops, verbose_flag);
    op_.reset();
    if (!fallback_.empty()) {
      std::cout << name << " on " << src_name << " not timed: " << fallback_ << std::endl;
      measure_ref().durations.clear();
    }
  }

  void prepareImpl(const cv::Mat& src) override { computeChecked(src); }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override { computeChecked(src); }

 private:
  void computeChecked(const cv::Mat& src) {
    compute(*op_, src);
    if (!needs_cuda_) return;
    // A device that fails, out of memory for one, falls back to the CPU, whose time is not the GPU's. Checked in every
    // run, because the next one tries the device again.
    const BackendChoice last = choice(*op_);
    if (last.backend != Backend::kCuda) fallback_ = last.reason;
  }

  Make make_;
  std::unique_ptr<Op> op_{};
  std::string fallback_{};
  bool needs_cuda_{false};
};

}  // namespace lsfm::perf
