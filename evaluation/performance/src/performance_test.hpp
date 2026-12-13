/// @file performance_test.hpp
/// @brief Common header for performance test executables

#pragma once

#include "evaluation/performance/support/parallel_bands.hpp"
#include <eval/cv_performance_task.hpp>
#include <opencv2/core.hpp>

#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <vector>


// The build defines ENABLE_CUDA with --//tools/bazel/features:cuda=true
#ifdef ENABLE_CUDA
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudaarithm.hpp>
#  include <opencv2/cudafilters.hpp>
#endif


#if CV_MAJOR_VERSION < 3
#  include <opencv2/core/ocl.hpp>
#  include <opencv2/ocl/ocl.hpp>
#endif

namespace lsfm {

/// @brief Function type for creating performance tests
using PerformanceTestCreator = std::function<CVPerformanceTestPtr(const DataProviderList&)>;

/// @brief Add a performance test directly
void addPerformanceTest(CVPerformanceTestPtr test);

/// @brief Add a performance test creator function
void addPerformanceTestCreator(PerformanceTestCreator creator);

/// @brief Get the list of registered performance tests
std::vector<CVPerformanceTestPtr>& getTests();

/// @brief Get the default data provider list
const DataProviderList& getDefaultProvider();

/// @brief Runs a CPU task, its warmup and every timed run, with OpenCV pinned
/// to one thread, and restores the thread count afterwards
///
/// The GPU comparison times each CPU task once single-threaded, through this
/// wrapper, and once on all cores. OpenCV parallelizes some calls on its own,
/// so a CPU task is only single-threaded with the count pinned.
/// @tparam Task A CVPerformanceTaskBase with a default constructor
template <class Task>
class SingleThreadedTask : public Task {
 public:
  using Task::run;
  using Task::Task;

 protected:
  /// @brief Runs the task's prepare, warmup and timed runs on one thread
  /// @param src_name Name of the source image
  /// @param src Input image
  /// @param loops Number of timed runs
  /// @param verbose_flag Whether to print timing information
  void run(const std::string& src_name, const cv::Mat& src, int loops, bool verbose_flag) override {
    const perf::SingleThreadScope single;
    Task::run(src_name, src, loops, verbose_flag);
  }
};

}  // namespace lsfm
