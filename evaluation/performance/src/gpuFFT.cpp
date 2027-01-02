/// @file gpuFFT.cpp
/// @brief GPU FFT performance tests comparing CPU, OpenCL and CUDA implementations

#include "performance_test.hpp"
#include <opencv2/core/ocl.hpp>
#include <opencv2/imgproc/imgproc.hpp>


using namespace lsfm;


// =============================================================================
// CPU FFT Performance Tasks
// =============================================================================

/// @brief CPU FFT of the whole image in one cv::dft call, timed
/// single-threaded through SingleThreadedTask
class EntryFFTCPU : public CVPerformanceTaskBase {
  cv::Mat padded_{};
  cv::Mat complexI_{};
  cv::Mat tmp_{};

 public:
  EntryFFTCPU() : CVPerformanceTaskBase("FFT CPU ST"), padded_(), complexI_(), tmp_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    int m = cv::getOptimalDFTSize(src.rows);
    int n = cv::getOptimalDFTSize(src.cols);
    cv::copyMakeBorder(src, padded_, 0, m - src.rows, 0, n - src.cols, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::Mat planes[] = {cv::Mat_<float>(padded_), cv::Mat::zeros(padded_.size(), CV_32F)};
    cv::merge(planes, 2, complexI_);
    cv::dft(complexI_, tmp_, cv::DFT_COMPLEX_OUTPUT);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    cv::dft(complexI_, tmp_, cv::DFT_COMPLEX_OUTPUT);
  }
};


/// @brief CPU FFT on all cores: its row pass and its column pass spread over
/// threads, with the single-threaded spectrum
class EntryFFTCPUMT : public CVPerformanceTaskBase {
  cv::Mat complexI_{};
  cv::Mat tmp_{};
  perf::DftBuffers buffers_{};

 public:
  EntryFFTCPUMT() : CVPerformanceTaskBase("FFT CPU MT"), complexI_(), tmp_(), buffers_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    cv::Mat padded;
    int m = cv::getOptimalDFTSize(src.rows);
    int n = cv::getOptimalDFTSize(src.cols);
    cv::copyMakeBorder(src, padded, 0, m - src.rows, 0, n - src.cols, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::Mat planes[] = {cv::Mat_<float>(padded), cv::Mat::zeros(padded.size(), CV_32F)};
    cv::merge(planes, 2, complexI_);
    perf::parallelDft(complexI_, tmp_, buffers_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    perf::parallelDft(complexI_, tmp_, buffers_);
  }
};


// =============================================================================
// OpenCL FFT Performance Tasks
// =============================================================================

/// @brief OpenCL FFT with memory transfer performance task
class EntryFFTCL : public CVPerformanceTaskBase {
  cv::Mat complexI_{};
  cv::UMat tmp_{};
  cv::Mat host_{};  // kept between runs, so its allocation is not timed

 public:
  EntryFFTCL() : CVPerformanceTaskBase("FFT CL"), complexI_(), tmp_(), host_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    cv::Mat padded;
    int m = cv::getOptimalDFTSize(src.rows);
    int n = cv::getOptimalDFTSize(src.cols);
    cv::copyMakeBorder(src, padded, 0, m - src.rows, 0, n - src.cols, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::Mat planes[] = {cv::Mat_<float>(padded), cv::Mat::zeros(padded.size(), CV_32F)};
    cv::merge(planes, 2, complexI_);
    cv::UMat in = complexI_.getUMat(cv::ACCESS_READ);
    cv::dft(in, tmp_, cv::DFT_COMPLEX_OUTPUT);
    tmp_.copyTo(host_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    cv::UMat in = complexI_.getUMat(cv::ACCESS_READ);
    cv::dft(in, tmp_, cv::DFT_COMPLEX_OUTPUT);
    tmp_.copyTo(host_);
  }
};

/// @brief OpenCL FFT without memory transfer (compute only) performance task
class EntryFFTCLNT : public CVPerformanceTaskBase {
  cv::Mat complexI_{};
  cv::UMat in_{};
  cv::UMat tmp_{};

 public:
  EntryFFTCLNT() : CVPerformanceTaskBase("FFT CL NT"), complexI_(), in_(), tmp_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    cv::Mat padded;
    int m = cv::getOptimalDFTSize(src.rows);
    int n = cv::getOptimalDFTSize(src.cols);
    cv::copyMakeBorder(src, padded, 0, m - src.rows, 0, n - src.cols, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::Mat planes[] = {cv::Mat_<float>(padded), cv::Mat::zeros(padded.size(), CV_32F)};
    cv::merge(planes, 2, complexI_);
    in_ = complexI_.getUMat(cv::ACCESS_READ);
    cv::dft(in_, tmp_, cv::DFT_COMPLEX_OUTPUT);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    in_ = complexI_.getUMat(cv::ACCESS_READ);
    cv::dft(in_, tmp_, cv::DFT_COMPLEX_OUTPUT);
    cv::ocl::finish();  // Synchronize to measure actual compute time, not queue time
  }
};


#ifdef ENABLE_CUDA
// =============================================================================
// CUDA FFT Performance Tasks
// =============================================================================

/// @brief CUDA FFT with memory transfer performance task
///
/// The FFT plan is made once per image size, in prepareImpl, and kept: a
/// cv::cuda::dft call would plan the transform again on every timed run.
class EntryFFTCuda : public CVPerformanceTaskBase {
  cv::Mat complexI_;
  cv::cuda::GpuMat in_;
  cv::cuda::GpuMat tmp_;
  cv::Ptr<cv::cuda::DFT> dft_{};
  cv::Mat host_;  // kept between runs, so its allocation is not timed

 public:
  EntryFFTCuda() : CVPerformanceTaskBase("FFT Cuda") {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    cv::Mat padded;
    int m = cv::getOptimalDFTSize(src.rows);
    int n = cv::getOptimalDFTSize(src.cols);
    cv::copyMakeBorder(src, padded, 0, m - src.rows, 0, n - src.cols, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::Mat planes[] = {cv::Mat_<float>(padded), cv::Mat::zeros(padded.size(), CV_32F)};
    cv::merge(planes, 2, complexI_);
    in_.upload(complexI_);
    dft_ = cv::cuda::createDFT(in_.size(), cv::DFT_COMPLEX_INPUT);
    dft_->compute(in_, tmp_);
    tmp_.download(host_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    in_.upload(complexI_);
    dft_->compute(in_, tmp_);
    tmp_.download(host_);
  }
};

/// @brief CUDA FFT without memory transfer (compute only) performance task
///
/// Keeps its FFT plan between runs, as EntryFFTCuda does.
class EntryFFTCudaNT : public CVPerformanceTaskBase {
  cv::cuda::GpuMat in_;
  cv::cuda::GpuMat tmp_;
  cv::Ptr<cv::cuda::DFT> dft_{};

 public:
  EntryFFTCudaNT() : CVPerformanceTaskBase("FFT Cuda NT") {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    cv::Mat padded;
    int m = cv::getOptimalDFTSize(src.rows);
    int n = cv::getOptimalDFTSize(src.cols);
    cv::copyMakeBorder(src, padded, 0, m - src.rows, 0, n - src.cols, cv::BORDER_CONSTANT, cv::Scalar::all(0));
    cv::Mat planes[] = {cv::Mat_<float>(padded), cv::Mat::zeros(padded.size(), CV_32F)};
    cv::Mat complexI;
    cv::merge(planes, 2, complexI);
    in_.upload(complexI);
    dft_ = cv::cuda::createDFT(in_.size(), cv::DFT_COMPLEX_INPUT);
    dft_->compute(in_, tmp_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    dft_->compute(in_, tmp_);
    cv::cuda::Stream::Null().waitForCompletion();  // time the transform, not its launch
  }
};
#endif


// =============================================================================
// Test Registration
// =============================================================================

/// @brief Create GPU FFT performance test with all tasks
CVPerformanceTestPtr createGpuFFTPerformanceTest(const DataProviderList& provider) {
  auto test = std::make_shared<CVPerformanceTest>(provider, "GPU FFT");

  test->input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryFFTCPU>>());
  test->input_tasks.push_back(std::make_shared<EntryFFTCPUMT>());
  // Without an OpenCL device a UMat is computed on the CPU, which is no GPU time
  if (cv::ocl::useOpenCL()) {
    test->input_tasks.push_back(std::make_shared<EntryFFTCL>());
    test->input_tasks.push_back(std::make_shared<EntryFFTCLNT>());
  }
#ifdef ENABLE_CUDA
  test->input_tasks.push_back(std::make_shared<EntryFFTCuda>());
  test->input_tasks.push_back(std::make_shared<EntryFFTCudaNT>());
#endif

  return test;
}

bool addGpuFFT() {
  addPerformanceTestCreator(createGpuFFTPerformanceTest);
  std::cout << "Added GPU FFT performance test" << std::endl;
  return true;
}

#ifdef ENABLE_CUDA
bool gpuFFTAdded = addGpuFFT();
#endif
