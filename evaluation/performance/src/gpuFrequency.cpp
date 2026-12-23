/// @file gpuFrequency.cpp
/// @brief GPU performance tests of the frequency-domain operators: the Log-Gabor
/// quadrature filter and phase congruency, on the CPU and switched by lib_gpu

#include "evaluation/performance/support/device_task.hpp"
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

#ifdef ENABLE_CUDA
namespace {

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
/// @tparam Op The CPU class, the multi-threaded baseline or the switched operator of lib_gpu
template <class Op>
class EntryFrequency : public perf::DeviceTask<Op> {
 public:
  using perf::DeviceTask<Op>::DeviceTask;
  using perf::DeviceTask<Op>::run;

 protected:
  void compute(Op& op, const cv::Mat& src) override {
    op.process(src);
    cv::Mat ox;
    cv::Mat oy;
    op.odd(ox, oy);
    if constexpr (std::is_base_of_v<PhaseCongruencyI<float>, Op>) {
      const cv::Mat magnitude = op.phaseCongruency();
    } else if constexpr (std::is_same_v<ParallelOperator, Op>) {
      const cv::Mat magnitude = op.magnitude();
    } else {
      const cv::Mat magnitude = op.odd();
    }
  }

  BackendChoice choice([[maybe_unused]] const Op& op) const override {
    if constexpr (requires { op.choice(); }) {
      return op.choice();
    } else {
      return {};
    }
  }
};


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
template <class Cpu, class Switched>
void addOperatorRows(CVPerformanceTest& test,
                     const std::string& name,
                     const typename EntryFrequency<Cpu>::Make& make_cpu,
                     const ParallelOperator::MakeBank& make_bank,
                     const std::function<std::unique_ptr<Switched>(const BackendPolicy&)>& make_switched) {
  const auto switched = [&](const std::string& row, BackendMode mode) {
    BackendPolicy policy;
    policy.mode = mode;
    test.input_tasks.push_back(std::make_shared<EntryFrequency<Switched>>(
        name + " Switched " + row, [make_switched, policy] { return make_switched(policy); },
        mode == BackendMode::kCuda));
  };

  test.input_tasks.push_back(std::make_shared<SingleThreadedTask<EntryFrequency<Cpu>>>(name + " CPU ST", make_cpu));
  test.input_tasks.push_back(std::make_shared<EntryFrequency<ParallelOperator>>(
      name + " CPU MT", [make_bank] { return std::make_unique<ParallelOperator>(make_bank); }));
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
      [spec](const BackendPolicy& policy) { return std::make_unique<SwitchedPhaseCongruency>(spec, policy); });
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

  addOperatorRows<Lgf, SwitchedQuadratureLgf>(
      *test, "QuadratureLGF", [] { return std::make_unique<Lgf>(); },
      [](const cv::Size& size) { return detail::make_quadrature_lgf_bank(size, QuadratureLgfSpec()); },
      [](const BackendPolicy& policy) { return std::make_unique<SwitchedQuadratureLgf>(QuadratureLgfSpec(), policy); });
  addPhaseCongruencyRows<PcLgf>(*test, "PCLgf", [] { return std::make_unique<PcLgf>(); }, PhaseCongruencyKind::kLgf);
  addPhaseCongruencyRows<PcSqf>(*test, "PCSqf", [] { return std::make_unique<PcSqf>(); }, PhaseCongruencyKind::kSqf);

  return test;
}

bool addGpuFrequency() {
  addPerformanceTestCreator(createGpuFrequencyPerformanceTest);
  std::cout << "Added GPU frequency performance test" << std::endl;
  return true;
}

bool gpuFrequencyAdded = addGpuFrequency();
#endif
