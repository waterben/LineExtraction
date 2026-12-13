/// @file gpuGradient.cpp
/// @brief GPU gradient performance tests: the Sobel x and y derivatives on the
/// CPU, single-threaded and on all cores, and with CUDA

#include "performance_test.hpp"
#include <opencv2/imgproc.hpp>


using namespace lsfm;

namespace {

/// @brief The Sobel kernel size every gradient task uses
constexpr int kSobelSize = 3;

}  // namespace


// =============================================================================
// CPU Gradient Performance Tasks
// =============================================================================

/// @brief CPU Sobel x and y derivatives of the whole image, timed
/// single-threaded through SingleThreadedTask
class EntryGradientCPU : public CVPerformanceTaskBase {
  cv::Mat dx_{};
  cv::Mat dy_{};

 public:
  EntryGradientCPU() : CVPerformanceTaskBase("Gradient CPU ST"), dx_(), dy_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override { compute(src); }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override { compute(src); }

 private:
  void compute(const cv::Mat& src) {
    cv::Sobel(src, dx_, CV_32F, 1, 0, kSobelSize);
    cv::Sobel(src, dy_, CV_32F, 0, 1, kSobelSize);
  }
};

/// @brief CPU Sobel x and y derivatives on all cores, in horizontal bands whose
/// result equals the whole-image call's
class EntryGradientCPUMT : public CVPerformanceTaskBase {
  cv::Mat dx_{};
  cv::Mat dy_{};
  perf::BandBuffers buffers_{};

 public:
  EntryGradientCPUMT() : CVPerformanceTaskBase("Gradient CPU MT"), dx_(), dy_(), buffers_() {}

 protected:
  void prepareImpl(const cv::Mat& src) override { perf::bandedSobel(src, dx_, dy_, CV_32F, kSobelSize, buffers_); }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override {
    perf::bandedSobel(src, dx_, dy_, CV_32F, kSobelSize, buffers_);
  }
};


#ifdef ENABLE_CUDA
// =============================================================================
// CUDA Gradient Performance Tasks
// =============================================================================

/// @brief CUDA Sobel x and y derivatives with the image's upload and both
/// derivatives' download
class EntryGradientCuda : public CVPerformanceTaskBase {
  cv::Ptr<cv::cuda::Filter> sobel_x_{};
  cv::Ptr<cv::cuda::Filter> sobel_y_{};
  cv::cuda::GpuMat in_{};
  cv::cuda::GpuMat dx_{};
  cv::cuda::GpuMat dy_{};
  cv::Mat dx_host_{};
  cv::Mat dy_host_{};

 public:
  EntryGradientCuda() : CVPerformanceTaskBase("Gradient Cuda") {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    sobel_x_ = cv::cuda::createSobelFilter(src.type(), CV_32FC1, 1, 0, kSobelSize);
    sobel_y_ = cv::cuda::createSobelFilter(src.type(), CV_32FC1, 0, 1, kSobelSize);
    compute(src);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override { compute(src); }

 private:
  void compute(const cv::Mat& src) {
    in_.upload(src);
    sobel_x_->apply(in_, dx_);
    sobel_y_->apply(in_, dy_);
    dx_.download(dx_host_);
    dy_.download(dy_host_);
  }
};

/// @brief CUDA Sobel x and y derivatives without any transfer (compute only)
class EntryGradientCudaNT : public CVPerformanceTaskBase {
  cv::Ptr<cv::cuda::Filter> sobel_x_{};
  cv::Ptr<cv::cuda::Filter> sobel_y_{};
  cv::cuda::GpuMat in_{};
  cv::cuda::GpuMat dx_{};
  cv::cuda::GpuMat dy_{};

 public:
  EntryGradientCudaNT() : CVPerformanceTaskBase("Gradient Cuda NT") {}

 protected:
  void prepareImpl(const cv::Mat& src) override {
    sobel_x_ = cv::cuda::createSobelFilter(src.type(), CV_32FC1, 1, 0, kSobelSize);
    sobel_y_ = cv::cuda::createSobelFilter(src.type(), CV_32FC1, 0, 1, kSobelSize);
    in_.upload(src);
    sobel_x_->apply(in_, dx_);
    sobel_y_->apply(in_, dy_);
  }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& /*src*/) override {
    sobel_x_->apply(in_, dx_);
    sobel_y_->apply(in_, dy_);
    cv::cuda::Stream::Null().waitForCompletion();  // time the filters, not their launch
  }
};


// =============================================================================
// Test Registration
// =============================================================================

/// @brief Create the GPU gradient performance test with all tasks
CVPerformanceTestPtr createGpuGradientPerformanceTest(const DataProviderList& provider) {
  auto test = std::make_shared<CVPerformanceTest>(provider, "GPU Gradient");

  test->input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryGradientCPU>>());
  test->input_tasks.push_back(std::make_shared<EntryGradientCPUMT>());
  test->input_tasks.push_back(std::make_shared<EntryGradientCuda>());
  test->input_tasks.push_back(std::make_shared<EntryGradientCudaNT>());

  return test;
}

bool addGpuGradient() {
  addPerformanceTestCreator(createGpuGradientPerformanceTest);
  std::cout << "Added GPU gradient performance test" << std::endl;
  return true;
}

bool gpuGradientAdded = addGpuGradient();
#endif
