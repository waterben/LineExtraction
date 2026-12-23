/// @file gpuLsd.cpp
/// @brief GPU performance tests of the line detectors, end to end: from the image to the line segments, with the
/// edges found by the CPU's edge source or by the switched one of lib_gpu, and `LsdChains`, which switches as a whole

#include "evaluation/performance/support/device_task.hpp"
#include "evaluation/performance/support/parallel_edges.hpp"
#include "performance_test.hpp"
#include <gpu/edge_source.hpp>
#include <gpu/lsd_chains.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_hcv.hpp>

#include <memory>
#include <sstream>
#include <string>
#include <utility>


using namespace lsfm;

#ifdef ENABLE_CUDA

namespace {

/// @brief A switched edge source that also tells when it turned to the CPU after the edges were found
///
/// Linking the edges falls back to the CPU on its own when the device fails, and only the warner of the context hears
/// of it.
/// @tparam CPU The CPU edge source
template <class CPU>
class WatchedEdgeSource : public SwitchedEdgeSource<CPU> {
 public:
  using SwitchedEdgeSource<CPU>::SwitchedEdgeSource;

  /// @brief Decide the images with a mode, and keep the warnings instead of printing them
  /// @param mode The mode
  void watch(BackendMode mode) {
    BackendPolicy policy;
    policy.mode = mode;
    BackendContext context = BackendContext::detect(policy);
    context.warner = &warner_;
    this->policy(policy, context);
  }

  /// @brief Where the last image ran
  /// @return The choice, which is the CPU once the source has warned
  BackendChoice watchedChoice() const {
    std::string warnings = warnings_.str();
    if (warnings.empty()) return this->choice();
    warnings.pop_back();  // the line break after the last one
    return {Backend::kCpu, std::move(warnings)};
  }

 private:
  std::ostringstream warnings_{};
  OnceWarner warner_{warnings_};
};

}  // namespace


// =============================================================================
// Line Detector Performance Task
// =============================================================================

/// @brief One line detector, timed from the image to its line segments
/// @tparam Detector A detector with one of the edge sources, or one that switches as a whole
template <class Detector>
class EntryLsd : public perf::DeviceTask<Detector> {
 public:
  using perf::DeviceTask<Detector>::DeviceTask;
  using perf::DeviceTask<Detector>::run;

 protected:
  void compute(Detector& detector, const cv::Mat& src) override { detector.detect(src); }

  BackendChoice choice([[maybe_unused]] const Detector& detector) const override {
    if constexpr (requires { detector.edgeSource().watchedChoice(); }) {
      return detector.edgeSource().watchedChoice();
    } else if constexpr (requires { detector.choice(); }) {
      return detector.choice();
    } else {
      return {};
    }
  }
};


namespace {

/// @brief The edge source the detectors use by default
/// @tparam NMS The suppression
template <class NMS>
using CpuEdges = EdgeSourceGRAD<DerivativeGradient<uchar, short, int, float, SobelDerivative, QuadraticMagnitude>,
                                NonMaximaSuppression<short, int, float, NMS>>;

using Nms8 = FastNMS8<short, int, float>;
using Nms4 = FastNMS4<short, int, float>;

/// @brief `LsdEL` and its parameters, those of the test `LSD`
struct El {
  static constexpr const char* kName = "EL";
  using Nms = Nms8;
  template <class Edges>
  using Detector = LsdEL<float, Vec2, Vec2i, Edges>;
  template <class Edges>
  static std::unique_ptr<Detector<Edges>> make() {
    return std::make_unique<Detector<Edges>>(0.004F, 0.012F, 15, 2.0F, 15, 0.0F, 0);
  }
};

/// @brief `LsdEP` and its parameters, those of the test `LSD`
struct Ep {
  static constexpr const char* kName = "EP";
  using Nms = Nms8;
  template <class Edges>
  using Detector = LsdEP<float, Vec2, false, Vec2i, Edges>;
  template <class Edges>
  static std::unique_ptr<Detector<Edges>> make() {
    return std::make_unique<Detector<Edges>>(0.004F, 0.012F, 15, 2.0F, 15, 2, 3, 3.0F, 5.0F, 0);
  }
};

/// @brief `LsdHoughP`, OpenCV's probabilistic Hough transform, and its parameters, those of the test `LSD`
struct HoughP {
  static constexpr const char* kName = "HoughP";
  using Nms = Nms8;
  template <class Edges>
  using Detector = LsdHoughP<float, Vec2, Edges>;
  template <class Edges>
  static std::unique_ptr<Detector<Edges>> make() {
    return std::make_unique<Detector<Edges>>(0.004F, 0.012F, 1.5, CV_PI / 180, 50, 15.0, 3.0);
  }
};

/// @brief `LsdHough`, which is `LsdLd` tracing the lines of OpenCV's Hough transform, with the detector's default
/// number of votes
struct Hough {
  static constexpr const char* kName = "Hough";
  using Nms = Nms4;
  template <class Edges>
  using Detector = LsdHough<float,
                            Vec2,
                            Vec2i,
                            LineTracer<float, Vec2, Vec2i, 4>,
                            PixelEstimator<float, Vec2i>,
                            FitLine<EigenFit<float, Vec2i>>,
                            Edges>;
  template <class Edges>
  static std::unique_ptr<Detector<Edges>> make() {
    return std::make_unique<Detector<Edges>>(0.004F, 0.012F, 15, 3, 0);
  }
};

/// @brief Add the rows of one detector: on one thread, with the edges on all cores, and on the switched edge source in
/// mode cpu, cuda and auto
///
/// The library has no multi-threaded detector. The CPU MT row spreads what the GPU rows move to the card, the edge
/// source, and the rest runs on one thread in every row.
/// @tparam Family The detector and its parameters
/// @param test The test the rows are added to
template <class Family>
void addDetectorRows(CVPerformanceTest& test) {
  using Cpu = CpuEdges<typename Family::Nms>;
  using Parallel = perf::ParallelEdgeSource<Cpu>;
  using Switched = WatchedEdgeSource<Cpu>;
  const std::string name = std::string("Lsd ") + Family::kName;

  using CpuTask = SingleThreadedTask<EntryLsd<typename Family::template Detector<Cpu>>>;
  test.input_tasks.push_back(std::make_shared<CpuTask>(name + " CPU ST", [] { return Family::template make<Cpu>(); }));
  test.input_tasks.push_back(std::make_shared<EntryLsd<typename Family::template Detector<Parallel>>>(
      name + " CPU MT", [] { return Family::template make<Parallel>(); }));

  const auto switched = [&](const std::string& row, BackendMode mode) {
    const auto make = [mode] {
      auto detector = Family::template make<Switched>();
      detector->edgeSource().watch(mode);
      return detector;
    };
    test.input_tasks.push_back(std::make_shared<EntryLsd<typename Family::template Detector<Switched>>>(
        name + " Switched " + row, make, mode == BackendMode::kCuda));
  };
  switched("CPU", BackendMode::kCpu);
  switched("Cuda", BackendMode::kCuda);
  switched("Auto", BackendMode::kAuto);
}

}  // namespace


// =============================================================================
// Test Registration
// =============================================================================

/// @brief Create the GPU line detector performance test with all tasks
CVPerformanceTestPtr createGpuLsdPerformanceTest(const DataProviderList& provider) {
  auto test = std::make_shared<CVPerformanceTest>(provider, "GPU Lsd");
  addDetectorRows<El>(*test);
  addDetectorRows<Ep>(*test);
  addDetectorRows<HoughP>(*test);
  addDetectorRows<Hough>(*test);
  return test;
}

/// @brief Create the performance test of `LsdChains`, which runs whole on the CPU or on the card: on one thread and in
/// mode cpu, cuda and auto, after `LsdCC`, whose rules it follows but for the linking and without its gap search
///
/// Mode cpu uses all cores, so it is the CPU MT row. The parameters are those of the test `LSD`.
CVPerformanceTestPtr createGpuLsdChainsPerformanceTest(const DataProviderList& provider) {
  using Chains = LsdChains<float>;
  const auto chains = [](BackendMode mode) {
    return [mode] {
      BackendPolicy policy;
      policy.mode = mode;
      return std::make_unique<Chains>(0.004F, 0.012F, 15, 0, 2.0F, 0, policy);
    };
  };
  const auto cc = [] { return std::make_unique<LsdCC<float>>(0.004F, 0.012F, 15, 3, 2.0F, 0); };

  auto test = std::make_shared<CVPerformanceTest>(provider, "GPU Lsd Chains");
  auto& tasks = test->input_tasks;
  tasks.push_back(std::make_shared<SingleThreadedTask<EntryLsd<LsdCC<float>>>>("Lsd CC CPU ST", cc));
  tasks.push_back(
      std::make_shared<SingleThreadedTask<EntryLsd<Chains>>>("Lsd Chains CPU ST", chains(BackendMode::kCpu)));
  tasks.push_back(std::make_shared<EntryLsd<Chains>>("Lsd Chains CPU MT", chains(BackendMode::kCpu)));
  tasks.push_back(std::make_shared<EntryLsd<Chains>>("Lsd Chains Cuda", chains(BackendMode::kCuda), true));
  tasks.push_back(std::make_shared<EntryLsd<Chains>>("Lsd Chains Auto", chains(BackendMode::kAuto)));
  return test;
}

bool addGpuLsd() {
  addPerformanceTestCreator(createGpuLsdPerformanceTest);
  addPerformanceTestCreator(createGpuLsdChainsPerformanceTest);
  std::cout << "Added GPU line detector performance tests" << std::endl;
  return true;
}

bool gpuLsdAdded = addGpuLsd();
#endif
