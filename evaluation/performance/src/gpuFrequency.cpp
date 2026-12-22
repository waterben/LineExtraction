/// @file gpuFrequency.cpp
/// @brief GPU performance tests of the frequency-domain operators: the Log-Gabor
/// quadrature filter and phase congruency, on the CPU and switched by lib_gpu

#include "evaluation/performance/support/parallel_frequency.hpp"
#include "performance_test.hpp"
#include <gpu/frequency.hpp>
#include <imgproc/pc_lgf.hpp>
#include <imgproc/pc_sqf.hpp>
#include <imgproc/quadratureLGF.hpp>

#include <optional>
#include <string>
#include <type_traits>


using namespace lsfm;

namespace {

/// @brief Whether both sides of an image's DFT size are odd, where the
/// difference of Poisson bank of PCSqf is not a number at the zero frequency
bool hasOddDftSides(const cv::Size& image) {
  return cv::getOptimalDFTSize(image.width) % 2 == 1 && cv::getOptimalDFTSize(image.height) % 2 == 1;
}

/// @brief The multi-threaded baseline as an operator that builds its filters for
/// the first image it gets
class ParallelOperator {
 public:
  /// @brief Creates the filter bank for an image size
  using MakeBank = std::function<detail::FrequencyBank(const cv::Size&)>;

  explicit ParallelOperator(MakeBank make_bank) : make_bank_(std::move(make_bank)) {}

  void process(const cv::Mat& src) {
    if (!filter_) filter_.emplace(make_bank_(src.size()));
    filter_->process(src);
  }
  void odd(cv::Mat& ox, cv::Mat& oy) const { filter_->odd(ox, oy); }
  cv::Mat magnitude() const { return filter_->magnitude(); }

 private:
  MakeBank make_bank_;
  std::optional<perf::ParallelFrequencyFilter> filter_{};
};

}  // namespace


// =============================================================================
// Frequency Operator Performance Task
// =============================================================================

/// @brief One frequency-domain operator, timed from the image to the results a
/// line detector reads: both odd components, for the non-maximum suppression,
/// and the magnitude it thresholds, which is the odd magnitude of a quadrature
/// filter and the phase congruency of a phase congruency operator
///
/// The operator is made for each image and freed after it: the filter banks and
/// buffers of all the tasks at once would not fit a GPU at ETH3D's size.
/// @tparam Op The CPU class, the multi-threaded baseline or the switched operator of lib_gpu
template <class Op>
class EntryFrequency : public CVPerformanceTaskBase {
 public:
  /// @brief Creates the operator of one image
  using Make = std::function<std::unique_ptr<Op>()>;

  using CVPerformanceTaskBase::run;

  /// @brief Construct a task
  /// @param name The row's name
  /// @param make Creates the operator
  /// @param sqf Whether the operator is PCSqf, which skips an image whose DFT size has two odd sides
  /// @param needs_cuda Whether the row is a GPU time, which is dropped when the operator ran on the CPU
  EntryFrequency(const std::string& name, Make make, bool sqf, bool needs_cuda = false)
      : CVPerformanceTaskBase(name), make_(std::move(make)), sqf_(sqf), needs_cuda_(needs_cuda) {}

 protected:
  void run(const std::string& src_name, const cv::Mat& src, int loops, bool verbose_flag) override {
    // An image without a time must not show the time of an earlier image of the same file name
    measures_.erase(src_name);
    if (sqf_ && hasOddDftSides(src.size())) return;
    op_ = make_();
    fallback_.clear();
    if (needs_cuda_)
      compute(src);  // shows whether the device takes the image, before the CPU runs every loop for nothing
    if (fallback_.empty()) CVPerformanceTaskBase::run(src_name, src, loops, verbose_flag);
    op_.reset();
    if (!fallback_.empty()) {
      std::cout << name << " on " << src_name << " not timed: " << fallback_ << std::endl;
      measure_ref().durations.clear();
    }
  }

  void prepareImpl(const cv::Mat& src) override { compute(src); }

  void runImpl(const std::string& /*src_name*/, const cv::Mat& src) override { compute(src); }

 private:
  void compute(const cv::Mat& src) {
    op_->process(src);
    cv::Mat ox;
    cv::Mat oy;
    op_->odd(ox, oy);
    if constexpr (std::is_base_of_v<PhaseCongruencyI<float>, Op>) {
      const cv::Mat magnitude = op_->phaseCongruency();
    } else if constexpr (std::is_same_v<ParallelOperator, Op>) {
      const cv::Mat magnitude = op_->magnitude();
    } else {
      const cv::Mat magnitude = op_->odd();
    }
    if constexpr (requires { op_->choice(); }) {
      // A device that fails, out of memory for one, falls back to the CPU, whose time is not the GPU's. Checked in
      // every run, because the next one tries the device again.
      if (needs_cuda_ && op_->backend() != Backend::kCuda) fallback_ = op_->choice().reason;
    }
  }

  Make make_;
  std::unique_ptr<Op> op_{};
  std::string fallback_{};
  bool sqf_{false};
  bool needs_cuda_{false};
};


#ifdef ENABLE_CUDA
namespace {

/// @brief Add the rows of one operator: its CPU class, timed single-threaded
/// through SingleThreadedTask, the same computation on all cores, and the
/// switched operator in mode cpu, cuda and auto
///
/// The CPU class runs on one thread however many OpenCV has, so the CPU MT row
/// is perf::ParallelFrequencyFilter with the same filters.
/// @param test The test the rows are added to
/// @param name The CPU class's name
/// @param make_cpu Creates the CPU class
/// @param make_bank Creates the filters of the multi-threaded baseline
/// @param make_switched Creates the switched operator for a policy
/// @param sqf Whether the operator is PCSqf
template <class Cpu, class Switched>
void addOperatorRows(CVPerformanceTest& test,
                     const std::string& name,
                     const typename EntryFrequency<Cpu>::Make& make_cpu,
                     const ParallelOperator::MakeBank& make_bank,
                     const std::function<std::unique_ptr<Switched>(const BackendPolicy&)>& make_switched,
                     bool sqf) {
  const auto switched = [&](const std::string& row, BackendMode mode) {
    BackendPolicy policy;
    policy.mode = mode;
    test.input_tasks.push_back(std::make_shared<EntryFrequency<Switched>>(
        name + " Switched " + row, [make_switched, policy] { return make_switched(policy); }, sqf,
        mode == BackendMode::kCuda));
  };

  test.input_tasks.push_back(
      std::make_shared<SingleThreadedTask<EntryFrequency<Cpu>>>(name + " CPU ST", make_cpu, sqf));
  test.input_tasks.push_back(std::make_shared<EntryFrequency<ParallelOperator>>(
      name + " CPU MT", [make_bank] { return std::make_unique<ParallelOperator>(make_bank); }, sqf));
  switched("CPU", BackendMode::kCpu);
  switched("Cuda", BackendMode::kCuda);
  switched("Auto", BackendMode::kAuto);
}

/// @brief Add the rows of one phase congruency operator with its default parameters
/// @param test The test the rows are added to
/// @param name The CPU class's name
/// @param make_cpu Creates the CPU class
/// @param kind The filter bank of the switched operator
template <class Cpu>
void addPhaseCongruencyRows(CVPerformanceTest& test,
                            const std::string& name,
                            const typename EntryFrequency<Cpu>::Make& make_cpu,
                            PhaseCongruencyKind kind) {
  PhaseCongruencySpec spec;
  spec.kind = kind;
  addOperatorRows<Cpu, SwitchedPhaseCongruency>(
      test, name, make_cpu, [spec](const cv::Size& size) { return detail::make_phase_congruency_bank(size, spec); },
      [spec](const BackendPolicy& policy) { return std::make_unique<SwitchedPhaseCongruency>(spec, policy); },
      kind == PhaseCongruencyKind::kSqf);
}

}  // namespace


// =============================================================================
// Test Registration
// =============================================================================

/// @brief Create the GPU frequency performance test with all tasks
CVPerformanceTestPtr createGpuFrequencyPerformanceTest(const DataProviderList& provider) {
  using Lgf = QuadratureLGF<uchar, float>;
  using PcLgf = PCLgf<uchar, float>;
  using PcSqf = PCSqf<uchar, float>;
  auto test = std::make_shared<CVPerformanceTest>(provider, "GPU Frequency");

  // The result table has a row for each image the first task timed, so the first one skips none
  addOperatorRows<Lgf, SwitchedQuadratureLgf>(
      *test, "QuadratureLGF", [] { return std::make_unique<Lgf>(); },
      [](const cv::Size& size) { return detail::make_quadrature_lgf_bank(size, QuadratureLgfSpec()); },
      [](const BackendPolicy& policy) { return std::make_unique<SwitchedQuadratureLgf>(QuadratureLgfSpec(), policy); },
      false);
  addPhaseCongruencyRows<PcLgf>(*test, "PCLgf", [] { return std::make_unique<PcLgf>(); }, PhaseCongruencyKind::kLgf);
  addPhaseCongruencyRows<PcSqf>(
      *test, "PCSqf",
      [] {
        auto op = std::make_unique<PcSqf>();
        // PCSqf builds its filter bank only for a new image size, and its constructor leaves behind the size
        // 128 x 128: a first image of that size would find no bank. An image of any other size builds it.
        op->process(cv::Mat(8, 8, CV_8UC1, cv::Scalar(0)));
        return op;
      },
      PhaseCongruencyKind::kSqf);

  return test;
}

bool addGpuFrequency() {
  addPerformanceTestCreator(createGpuFrequencyPerformanceTest);
  std::cout << "Added GPU frequency performance test" << std::endl;
  return true;
}

bool gpuFrequencyAdded = addGpuFrequency();
#endif
