/// @file gpuConv.cpp
/// @brief GPU Convolution performance tests comparing CPU, OpenCL and CUDA implementations

#include "performance_test.hpp"
#include <opencv2/core/ocl.hpp>
#include <opencv2/imgproc.hpp>


using namespace lsfm;


// =============================================================================
// CPU Convolution Performance Tasks
// =============================================================================

/// @brief CPU Gaussian convolution of the whole image in one call, timed
/// single-threaded through SingleThreadedTask
template <int KS>
class EntryConvCPU : public CVPerformanceTaskBase {
  cv::Mat tmp_{};

 public:
  EntryConvCPU() : CVPerformanceTaskBase("Conv CPU ST " + std::to_string(KS)), tmp_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override { cv::GaussianBlur(src, tmp_, cv::Size(KS, KS), 0); }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override {
    cv::GaussianBlur(src, tmp_, cv::Size(KS, KS), 0);
  }
};

/// @brief CPU Gaussian convolution on all cores, in horizontal bands whose
/// result equals the whole-image call's
template <int KS>
class EntryConvCPUMT : public CVPerformanceTaskBase {
  cv::Mat tmp_{};
  perf::BandBuffers buffers_{};

 public:
  EntryConvCPUMT() : CVPerformanceTaskBase("Conv CPU MT " + std::to_string(KS)), tmp_(), buffers_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override { perf::bandedGaussianBlur(src, tmp_, cv::Size(KS, KS), 0, buffers_); }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override {
    perf::bandedGaussianBlur(src, tmp_, cv::Size(KS, KS), 0, buffers_);
  }
};


// =============================================================================
// OpenCL Convolution Performance Tasks
// =============================================================================

/// @brief OpenCL Gaussian convolution with memory transfer performance task
template <int KS>
class EntryConvCL : public CVPerformanceTaskBase {
  cv::UMat tmp_{};
  cv::Mat host_{};  // kept between runs, so its allocation is not timed

 public:
  EntryConvCL() : CVPerformanceTaskBase("Conv CL " + std::to_string(KS)), tmp_(), host_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    cv::UMat in = src.getUMat(cv::ACCESS_READ);
    cv::GaussianBlur(in, tmp_, cv::Size(KS, KS), 0);
    tmp_.copyTo(host_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override {
    cv::UMat in = src.getUMat(cv::ACCESS_READ);
    cv::GaussianBlur(in, tmp_, cv::Size(KS, KS), 0);
    tmp_.copyTo(host_);
  }
};

/// @brief OpenCL Gaussian convolution without memory transfer (compute only) performance task
template <int KS>
class EntryConvCLNT : public CVPerformanceTaskBase {
  cv::UMat in_{};
  cv::UMat tmp_{};

 public:
  EntryConvCLNT() : CVPerformanceTaskBase("Conv CL NT " + std::to_string(KS)), in_(), tmp_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    in_ = src.getUMat(cv::ACCESS_READ);
    cv::GaussianBlur(in_, tmp_, cv::Size(KS, KS), 0);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override {
    in_ = src.getUMat(cv::ACCESS_READ);
    cv::GaussianBlur(in_, tmp_, cv::Size(KS, KS), 0);
    cv::ocl::finish();  // Synchronize to measure actual compute time, not queue time
  }
};


#ifdef ENABLE_CUDA
// =============================================================================
// CUDA Convolution Performance Tasks
// =============================================================================

/// @brief CUDA Gaussian convolution with memory transfer performance task
template <int KS>
class EntryConvCuda : public CVPerformanceTaskBase {
  cv::Ptr<cv::cuda::Filter> gauss_;
  cv::cuda::GpuMat in_;
  cv::cuda::GpuMat tmp_;
  cv::Mat host_;  // kept between runs, so its allocation is not timed

 public:
  EntryConvCuda() : CVPerformanceTaskBase("Conv Cuda " + std::to_string(KS)) {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    gauss_ = cv::cuda::createGaussianFilter(src.type(), src.type(), cv::Size(KS, KS), 0);
    in_.upload(src);
    gauss_->apply(in_, tmp_);
    tmp_.download(host_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override {
    in_.upload(src);
    gauss_->apply(in_, tmp_);
    tmp_.download(host_);
  }
};

/// @brief CUDA Gaussian convolution without memory transfer (compute only) performance task
template <int KS>
class EntryConvCudaNT : public CVPerformanceTaskBase {
  cv::Ptr<cv::cuda::Filter> gauss_;
  cv::cuda::GpuMat in_;
  cv::cuda::GpuMat tmp_;

 public:
  EntryConvCudaNT() : CVPerformanceTaskBase("Conv Cuda NT " + std::to_string(KS)) {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    gauss_ = cv::cuda::createGaussianFilter(src.type(), src.type(), cv::Size(KS, KS), 0);
    in_.upload(src);
    gauss_->apply(in_, tmp_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override { gauss_->apply(in_, tmp_); }
};
#endif


// =============================================================================
// Test Registration
// =============================================================================

/// @brief Create GPU convolution performance test with all tasks
CVPerformanceTestPtr createGpuConvPerformanceTest(const DataProviderList& provider) {
  auto test = std::make_shared<CVPerformanceTest>(provider, "GPU Conv");

  test->input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryConvCPU<3>>>());
  test->input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryConvCPU<7>>>());
  test->input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryConvCPU<15>>>());
  test->input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryConvCPU<31>>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCPUMT<3>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCPUMT<7>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCPUMT<15>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCPUMT<31>>());
  // Without an OpenCL device a UMat is computed on the CPU, which is no GPU time
  if (cv::ocl::useOpenCL()) {
    test->input_tasks.push_back(std::make_shared<EntryConvCL<3>>());
    test->input_tasks.push_back(std::make_shared<EntryConvCL<7>>());
    test->input_tasks.push_back(std::make_shared<EntryConvCL<15>>());
    test->input_tasks.push_back(std::make_shared<EntryConvCL<31>>());
  }

#ifdef ENABLE_CUDA
  test->input_tasks.push_back(std::make_shared<EntryConvCuda<3>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCuda<7>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCuda<15>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCuda<31>>());
#endif

  if (cv::ocl::useOpenCL()) {
    test->input_tasks.push_back(std::make_shared<EntryConvCLNT<3>>());
    test->input_tasks.push_back(std::make_shared<EntryConvCLNT<7>>());
    test->input_tasks.push_back(std::make_shared<EntryConvCLNT<15>>());
    test->input_tasks.push_back(std::make_shared<EntryConvCLNT<31>>());
  }

#ifdef ENABLE_CUDA
  test->input_tasks.push_back(std::make_shared<EntryConvCudaNT<3>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCudaNT<7>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCudaNT<15>>());
  test->input_tasks.push_back(std::make_shared<EntryConvCudaNT<31>>());
#endif

  return test;
}

bool addGpuConv() {
  addPerformanceTestCreator(createGpuConvPerformanceTest);
  std::cout << "Added GPU Conv performance test" << std::endl;
  return true;
}

#ifdef ENABLE_CUDA
bool gpuConvAdded = addGpuConv();
#endif
