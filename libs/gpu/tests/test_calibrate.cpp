/// @file test_calibrate.cpp
/// @brief Tests of the calibration of the gradients, the edge sources, the frequency operators, matching, the line
/// descriptors, the line filters, the line matchers and the line chain detector, and of the command that runs it

#include <gpu/calibrate.hpp>
#include <gpu/detail/line_views.hpp>
#include <gpu/detail/stroke_image.hpp>
#include <gpu/edge_source.hpp>
#include <gpu/line_matcher.hpp>
#include <gpu/lsd_chains.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>
#include <variant>
#include <vector>

namespace {

using lsfm::CalibrationHost;
using lsfm::CalibrationRequest;
using lsfm::CalibrationSample;
using lsfm::CudaDevice;
using lsfm::EdgeCalibrationSpec;
using lsfm::FrequencyCalibrationSpec;
using lsfm::GradientKind;
using lsfm::GradientSpec;
using lsfm::PhaseCongruencyKind;
using lsfm::PhaseCongruencySpec;
using lsfm::QuadratureLgfSpec;

CudaDevice stub_device() {
  CudaDevice device;
  device.name = "Stub GPU";
  device.major = 8;
  device.minor = 6;
  device.total_memory = 1U << 30;
  device.compatible = true;
  return device;
}

/// @brief A sample whose GPU wins from 1 000 000 pixels on, or never.
CalibrationSample stub_sample(const cv::Size& size, bool never) {
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(size.area());
  sample.cpu_ms = static_cast<double>(sample.pixels) * 1e-6;
  sample.gpu_ms = never ? sample.cpu_ms * 2.0 : (sample.pixels >= 1000000 ? sample.cpu_ms * 0.5 : sample.cpu_ms * 2.0);
  return sample;
}

/// @brief A host whose GPU wins from 1 000 000 pixels on, except for a 3x3 Sobel and `pc_sqf`, where it never wins.
CalibrationHost stub_host(int* calls = nullptr) {
  CalibrationHost host;
  host.device = [](int index) -> std::optional<CudaDevice> {
    if (index != 0) return std::nullopt;
    return stub_device();
  };
  host.time = [calls](const GradientSpec& spec, const cv::Size& size, int repetitions, int) {
    if (calls != nullptr) ++*calls;
    EXPECT_GE(repetitions, 1);
    return stub_sample(size, spec.kind == GradientKind::kSobel && spec.kernel_size == 3);
  };
  host.time_frequency = [calls](const FrequencyCalibrationSpec& spec, const cv::Size& size, int repetitions, int) {
    if (calls != nullptr) ++*calls;
    EXPECT_GE(repetitions, 1);
    const auto* congruency = std::get_if<PhaseCongruencySpec>(&spec);
    return stub_sample(size, congruency != nullptr && congruency->kind == PhaseCongruencyKind::kSqf);
  };
  return host;
}

lsfm::EnvironmentLookup environment_with(const std::string& calibration_path) {
  return [calibration_path](const std::string& name) -> std::optional<std::string> {
    if (name == "LSFM_CALIBRATION" && !calibration_path.empty()) return calibration_path;
    return std::nullopt;
  };
}

/// @brief True when the job requires a device: a missing one then fails a device case instead of skipping it.
bool device_required() { return !lsfm::process_environment()("LSFM_REQUIRE_CUDA_DEVICE").value_or("").empty(); }

class CalibrateFixture : public ::testing::Test {
 protected:
  void SetUp() override {
    dir_ = std::filesystem::temp_directory_path() /
           ("lsfm_calibrate_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + "_" +
            ::testing::UnitTest::GetInstance()->current_test_info()->name());
    std::filesystem::remove_all(dir_);
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }
  std::filesystem::path dir_{};
};

TEST(Calibrate, DefaultsCoverTheRangeTheDroneUses) {
  const auto sizes = lsfm::default_calibration_sizes();
  ASSERT_GE(sizes.size(), 5U);
  EXPECT_LE(sizes.front().area(), 20000);
  EXPECT_GE(sizes.back().area(), 8000000);
  for (std::size_t i = 1; i < sizes.size(); ++i) EXPECT_GT(sizes[i].area(), sizes[i - 1].area());
  EXPECT_GE(lsfm::default_calibration_specs().size(), 3U);
}

TEST(Calibrate, TheTimingsBecomeACalibration) {
  int calls = 0;
  CalibrationRequest request;
  request.sizes = {cv::Size(500, 500), cv::Size(1000, 1000), cv::Size(2000, 1000)};
  const lsfm::Calibration calibration = lsfm::calibrate_gradient(request, stub_host(&calls));

  EXPECT_EQ(calls, static_cast<int>(lsfm::default_calibration_specs().size() * request.sizes.size()));
  EXPECT_EQ(calibration.device().name, "Stub GPU");
  ASSERT_EQ(calibration.entries().size(), lsfm::default_calibration_specs().size());
  EXPECT_EQ(calibration.min_pixels("gradient.sobel.7"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.min_pixels("gradient.scharr.3"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.min_pixels("gradient.gaussian.7"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.min_pixels("gradient.sobel.3"), std::optional<std::uint64_t>(lsfm::kNeverPixels));
  const auto& samples = calibration.entries().at("gradient.sobel.7").samples;
  ASSERT_EQ(samples.size(), 3U);
  EXPECT_EQ(samples.front().pixels, 250000U);
}

TEST(Calibrate, ARequestNamesItsOwnGradients) {
  CalibrationRequest request;
  GradientSpec spec;
  spec.kind = GradientKind::kScharr;
  request.specs = {spec};
  request.sizes = {cv::Size(100, 100), cv::Size(2000, 2000)};
  const lsfm::Calibration calibration = lsfm::calibrate_gradient(request, stub_host());
  ASSERT_EQ(calibration.entries().size(), 1U);
  EXPECT_TRUE(calibration.entries().count("gradient.scharr.3") == 1);
}

TEST(Calibrate, AMachineWithoutADeviceCannotBeCalibrated) {
  CalibrationRequest request;
  request.device = 3;
  int calls = 0;
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_gradient(request, stub_host(&calls))), std::runtime_error);
  EXPECT_EQ(calls, 0);
  if (!lsfm::cuda_available(0)) {
    request.device = 0;
    EXPECT_THROW(static_cast<void>(lsfm::calibrate_gradient(request, lsfm::machine_calibration_host())),
                 std::runtime_error);
  }
}

TEST(Calibrate, BadRequestsAreRefused) {
  CalibrationRequest request;
  request.repetitions = 0;
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_gradient(request, stub_host())), std::invalid_argument);
  request.repetitions = 3;
  request.sizes = {cv::Size(0, 10)};
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_gradient(request, stub_host())), std::invalid_argument);

  int calls = 0;
  request.sizes = {cv::Size(640, 480), cv::Size(480, 640)};
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_gradient(request, stub_host(&calls))), std::invalid_argument);
  request.sizes = {cv::Size(100, 100)};
  CalibrationHost no_timer = stub_host(&calls);
  no_timer.time = nullptr;
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_gradient(request, no_timer)), std::invalid_argument);
  EXPECT_EQ(calls, 0);
}

TEST(CalibrateFrequency, TheDefaultsNameTheOperationsTheOperatorsAskFor) {
  std::vector<std::string> names;
  for (const FrequencyCalibrationSpec& spec : lsfm::default_frequency_calibration_specs()) {
    names.push_back(lsfm::frequency_operation(spec));
  }
  EXPECT_EQ(names,
            (std::vector<std::string>{"frequency.quadrature_lgf.1", "frequency.pc_lgf.4", "frequency.pc_sqf.4"}));

  lsfm::BackendContext context;
  context.cuda_usable = false;
  const lsfm::SwitchedQuadratureLgf quadrature(QuadratureLgfSpec(), lsfm::BackendPolicy(), context);
  EXPECT_EQ(quadrature.operation(), names[0]);
  const lsfm::SwitchedPhaseCongruency congruency(PhaseCongruencySpec(), lsfm::BackendPolicy(), context);
  EXPECT_EQ(congruency.operation(), names[1]);
}

TEST(CalibrateFrequency, TheTimingsAreAddedToTheCalibration) {
  int calls = 0;
  CalibrationRequest request;
  request.sizes = {cv::Size(500, 500), cv::Size(1000, 1000), cv::Size(2000, 1000)};
  const CalibrationHost host = stub_host(&calls);
  lsfm::Calibration calibration = lsfm::calibrate_gradient(request, host);
  const auto gradients = calibration.entries();
  calls = 0;

  lsfm::calibrate_frequency(calibration, request, host);

  EXPECT_EQ(calls, static_cast<int>(3 * request.sizes.size()));
  ASSERT_EQ(calibration.entries().size(), gradients.size() + 3);
  for (const auto& [operation, entry] : gradients) EXPECT_EQ(calibration.entries().at(operation), entry) << operation;
  EXPECT_EQ(calibration.min_pixels("frequency.quadrature_lgf.1"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.min_pixels("frequency.pc_lgf.4"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.min_pixels("frequency.pc_sqf.4"), std::optional<std::uint64_t>(lsfm::kNeverPixels));
  const auto& samples = calibration.entries().at("frequency.pc_lgf.4").samples;
  ASSERT_EQ(samples.size(), 3U);
  EXPECT_EQ(samples.front().pixels, 250000U);
}

TEST(CalibrateFrequency, ARequestNamesItsOwnOperators) {
  CalibrationRequest request;
  PhaseCongruencySpec spec;
  spec.kind = PhaseCongruencyKind::kSqf;
  spec.scales = 3;
  request.frequency_specs = {spec};
  request.sizes = {cv::Size(100, 100), cv::Size(2000, 2000)};
  lsfm::Calibration calibration(stub_device());
  lsfm::calibrate_frequency(calibration, request, stub_host());
  ASSERT_EQ(calibration.entries().size(), 1U);
  EXPECT_EQ(calibration.entries().count("frequency.pc_sqf.3"), 1U);
}

TEST(CalibrateFrequency, NothingIsTimedWithoutADevice) {
  CalibrationRequest request;
  request.device = 3;
  int calls = 0;
  lsfm::Calibration calibration(stub_device());
  EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, stub_host(&calls)), std::runtime_error);
  EXPECT_EQ(calls, 0);

  request.device = 0;
  CalibrationHost no_timer = stub_host(&calls);
  no_timer.time_frequency = nullptr;
  EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, no_timer), std::invalid_argument);
  EXPECT_EQ(calls, 0);
  EXPECT_TRUE(calibration.entries().empty());

  if (!lsfm::cuda_available(0)) {
    EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, lsfm::machine_calibration_host()), std::runtime_error);
  }
}

TEST(CalibrateFrequency, BadRequestsAreRefused) {
  int calls = 0;
  const CalibrationHost host = stub_host(&calls);
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 0;
  EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, host), std::invalid_argument);
  request.repetitions = 3;
  request.sizes = {cv::Size(0, 10)};
  EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, host), std::invalid_argument);
  request.sizes = {cv::Size(640, 480), cv::Size(480, 640)};
  EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, host), std::invalid_argument);

  CudaDevice other = stub_device();
  other.name = "Another GPU";
  lsfm::Calibration of_another_device(other);
  request.sizes = {cv::Size(100, 100)};
  EXPECT_THROW(lsfm::calibrate_frequency(of_another_device, request, host), std::invalid_argument);
  EXPECT_EQ(calls, 0);
}

TEST(CalibrateFrequency, AFailedTimingLeavesTheCalibrationUnchanged) {
  CalibrationHost host = stub_host();
  host.time_frequency = [](const FrequencyCalibrationSpec& spec, const cv::Size& size, int, int) {
    if (std::holds_alternative<PhaseCongruencySpec>(spec)) throw std::runtime_error("out of device memory");
    return stub_sample(size, false);
  };
  CalibrationRequest request;
  request.sizes = {cv::Size(100, 100)};
  lsfm::Calibration calibration(stub_device());
  EXPECT_THROW(lsfm::calibrate_frequency(calibration, request, host), std::runtime_error);
  EXPECT_TRUE(calibration.entries().empty());
}

// A bank of one scale stays on the CPU on every machine, so the timer of this machine has to refuse it.
TEST(CalibrateFrequency, TheMachineTimerRefusesAPathThatDidNotRunOnTheDevice) {
  PhaseCongruencySpec spec;
  spec.scales = 1;
  try {
    static_cast<void>(lsfm::machine_calibration_host().time_frequency(spec, cv::Size(64, 48), 1, 0));
    FAIL() << "the timer accepted a CPU run as the GPU's";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("the GPU path did not run for frequency.pc_lgf.1"), std::string::npos)
        << e.what();
  }
}

TEST(CalibrateFrequency, TheMachineTimerTimesEveryDefaultOperatorOnADevice) {
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  const CalibrationHost host = lsfm::machine_calibration_host();
  for (const FrequencyCalibrationSpec& spec : lsfm::default_frequency_calibration_specs()) {
    const CalibrationSample sample = host.time_frequency(spec, cv::Size(160, 120), 1, 0);
    EXPECT_EQ(sample.pixels, 19200U) << lsfm::frequency_operation(spec);
    EXPECT_GT(sample.cpu_ms, 0.0) << lsfm::frequency_operation(spec);
    EXPECT_GT(sample.gpu_ms, 0.0) << lsfm::frequency_operation(spec);
  }
}

TEST_F(CalibrateFixture, CalibrateCommandWritesTheFrequencyOperationsBesideTheGradients) {
  const std::string path = (dir_ / "calibration.json").string();
  std::ostringstream out;
  std::ostringstream err;
  const int code = lsfm::run_calibrate_command({"--sizes", "500x500,1000x1000,2000x1000", "--repetitions", "3"}, out,
                                               err, stub_host(), environment_with(path));
  EXPECT_EQ(code, 0) << err.str();
  EXPECT_NE(out.str().find("frequency.quadrature_lgf.1: the GPU wins from 1000000 pixels"), std::string::npos)
      << out.str();
  EXPECT_NE(out.str().find("frequency.pc_lgf.4: the GPU wins from 1000000 pixels"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("frequency.pc_sqf.4: the GPU never wins"), std::string::npos) << out.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path);
  EXPECT_EQ(loaded.entries().size(), lsfm::default_calibration_specs().size() + 3);
  EXPECT_EQ(loaded.min_pixels("gradient.sobel.7"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(loaded.min_pixels("frequency.pc_lgf.4"), std::optional<std::uint64_t>(1000000));
}

TEST_F(CalibrateFixture, AnOperatorTheDeviceCannotRunIsReportedAndTheOthersAreWritten) {
  const std::string path = (dir_ / "calibration.json").string();
  CalibrationHost host = stub_host();
  host.time_frequency = [](const FrequencyCalibrationSpec& spec, const cv::Size& size, int, int) {
    const auto* congruency = std::get_if<PhaseCongruencySpec>(&spec);
    if (congruency != nullptr && congruency->kind == PhaseCongruencyKind::kLgf && size.width == 2000)
      throw std::runtime_error("out of device memory");
    return stub_sample(size, false);
  };
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command({"--sizes", "500x500,2000x1000"}, out, err, host, environment_with(path)), 1);
  EXPECT_NE(err.str().find("frequency.pc_lgf.4 is not in the calibration: out of device memory"), std::string::npos)
      << err.str();
  EXPECT_EQ(out.str().find("frequency.pc_lgf.4"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("frequency.pc_sqf.4: the GPU wins from"), std::string::npos) << out.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path);
  EXPECT_EQ(loaded.entries().size(), lsfm::default_calibration_specs().size() + 2);
  EXPECT_EQ(loaded.entries().count("frequency.pc_lgf.4"), 0U);
}

TEST_F(CalibrateFixture, AHostThatCannotTimeTheFrequencyOperatorsWritesNoFile) {
  const std::string path = (dir_ / "calibration.json").string();
  int calls = 0;
  CalibrationHost host = stub_host(&calls);
  host.time_frequency = nullptr;
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command({"--sizes", "100x100,2000x2000"}, out, err, host, environment_with(path)), 1);
  EXPECT_NE(err.str().find("no timer for the frequency operators"), std::string::npos) << err.str();
  EXPECT_EQ(calls, 0);
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(CalibrateFixture, CalibrateCommandWritesTheFileThePolicyReads) {
  const std::string path = (dir_ / "calibration.json").string();
  std::ostringstream out;
  std::ostringstream err;
  const int code = lsfm::run_calibrate_command({"--sizes", "500x500,1000x1000,2000x1000", "--repetitions", "3"}, out,
                                               err, stub_host(), environment_with(path));
  EXPECT_EQ(code, 0) << err.str();
  EXPECT_EQ(err.str(), "");
  EXPECT_NE(out.str().find("gradient.sobel.7: the GPU wins from 1000000 pixels"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("gradient.sobel.3: the GPU never wins"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find(path), std::string::npos);

  const lsfm::Calibration loaded = lsfm::Calibration::load(path);
  EXPECT_EQ(loaded.device().name, "Stub GPU");
  EXPECT_EQ(loaded.min_pixels("gradient.gaussian.7"), std::optional<std::uint64_t>(1000000));
}

TEST_F(CalibrateFixture, AnExplicitOutputWinsOverTheEnvironment) {
  const std::string explicit_path = (dir_ / "explicit.json").string();
  const std::string env_path = (dir_ / "env.json").string();
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command({"--out", explicit_path, "--sizes", "100x100,2000x2000"}, out, err, stub_host(),
                                        environment_with(env_path)),
            0)
      << err.str();
  EXPECT_TRUE(std::filesystem::exists(explicit_path));
  EXPECT_FALSE(std::filesystem::exists(env_path));
}

TEST_F(CalibrateFixture, AMachineWithoutADeviceWritesNoFile) {
  const std::string path = (dir_ / "calibration.json").string();
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command({"--device", "5"}, out, err, stub_host(), environment_with(path)), 1);
  EXPECT_NE(err.str().find("no usable CUDA device 5"), std::string::npos) << err.str();
  EXPECT_FALSE(std::filesystem::exists(path));
}

TEST_F(CalibrateFixture, UsageErrorsAreReported) {
  const std::string path = (dir_ / "calibration.json").string();
  const std::vector<std::vector<std::string>> bad = {
      {"--frobnicate", "1"},      {"--device"},        {"--device", "-1"},    {"--repetitions", "0"},
      {"--sizes", "10"},          {"--sizes", "0x10"}, {"--sizes", "10x10,"}, {"--repetitions", "3x"},
      {"--device", "99999999999"}};
  for (const auto& args : bad) {
    std::ostringstream out;
    std::ostringstream err;
    EXPECT_EQ(lsfm::run_calibrate_command(args, out, err, stub_host(), environment_with(path)), 2) << args.front();
    EXPECT_NE(err.str().find("lsfm_gpu_calibrate:"), std::string::npos);
  }
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command({}, out, err, stub_host(), environment_with("")), 2);
  EXPECT_NE(err.str().find("no place to write"), std::string::npos);
  EXPECT_FALSE(std::filesystem::exists(path));
}

/// @brief `stub_host` with an edge source timer whose GPU wins from 1 000 000 pixels on, but never for Scharr.
CalibrationHost edge_host(int* calls = nullptr) {
  CalibrationHost host = stub_host();
  host.time_edges = [calls](EdgeCalibrationSpec spec, const cv::Size& size, int repetitions, int device) {
    if (calls != nullptr) ++*calls;
    EXPECT_GE(repetitions, 1);
    EXPECT_EQ(device, 0);
    return stub_sample(size, spec == EdgeCalibrationSpec::kScharr);
  };
  return host;
}

const char* const kEdgeOperations[] = {"edges.sobel.3", "edges.scharr.3", "edges.sobel.3.laplace.3"};

TEST(CalibrateEdges, TheDefaultsNameTheOperationsTheSourcesAskFor) {
  std::vector<std::string> names;
  for (const EdgeCalibrationSpec spec : lsfm::default_edge_calibration_specs()) {
    names.push_back(lsfm::edge_operation(spec));
  }
  EXPECT_EQ(names, std::vector<std::string>(std::begin(kEdgeOperations), std::end(kEdgeOperations)));

  // The sources that a detector uses ask the policy about the same names.
  lsfm::SwitchedSobelEdgeSource<float> source;
  EXPECT_EQ(source.operation(), names[0]);
  EXPECT_EQ(lsfm::SwitchedLaplaceEdgeSource<float>().operation(), names[2]);
  source.value("grad_kernel_size", 5);
  EXPECT_EQ(source.operation(), "edges.sobel.5");
}

TEST(CalibrateEdges, AnImageTheBorderCoversIsRefusedBeforeTheCpuRunsIt) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  for (const EdgeCalibrationSpec spec : lsfm::default_edge_calibration_specs()) {
    try {
      static_cast<void>(host.time_edges(spec, cv::Size(100, 1), 1, 0));
      FAIL() << "expected an exception";
    } catch (const std::runtime_error& e) {
      EXPECT_EQ(std::string(e.what()), "nms_border leaves no pixel of 100x1");
    }
  }
}

TEST(CalibrateEdges, TheTimingsAreAddedToTheCalibration) {
  int calls = 0;
  CalibrationRequest request;
  request.sizes = {cv::Size(500, 500), cv::Size(1000, 1000), cv::Size(2000, 1000)};
  const CalibrationHost host = edge_host(&calls);
  lsfm::Calibration calibration = lsfm::calibrate_gradient(request, host);
  const auto gradients = calibration.entries();

  lsfm::calibrate_edges(calibration, request, host);

  EXPECT_EQ(calls, 9);
  ASSERT_EQ(calibration.entries().size(), gradients.size() + 3);
  for (const auto& [operation, entry] : gradients) EXPECT_EQ(calibration.entries().at(operation), entry) << operation;
  EXPECT_EQ(calibration.min_pixels("edges.sobel.3"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.min_pixels("edges.scharr.3"), std::optional<std::uint64_t>(lsfm::kNeverPixels));
  EXPECT_EQ(calibration.min_pixels("edges.sobel.3.laplace.3"), std::optional<std::uint64_t>(1000000));

  request.edge_specs = {EdgeCalibrationSpec::kLaplace};
  lsfm::Calibration one(stub_device());
  lsfm::calibrate_edges(one, request, host);
  EXPECT_EQ(one.entries().size(), 1U);
  EXPECT_EQ(one.entries().count("edges.sobel.3.laplace.3"), 1U);
}

TEST(CalibrateEdges, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  int calls = 0;
  const CalibrationHost host = edge_host(&calls);
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.sizes = {cv::Size(100, 100)};
  request.device = 3;
  EXPECT_THROW(lsfm::calibrate_edges(calibration, request, host), std::runtime_error);
  request.device = 0;
  request.repetitions = 0;
  EXPECT_THROW(lsfm::calibrate_edges(calibration, request, host), std::invalid_argument);
  request.repetitions = 1;
  EXPECT_THROW(lsfm::calibrate_edges(calibration, request, stub_host()), std::invalid_argument);
  CudaDevice other = stub_device();
  other.name = "Another GPU";
  lsfm::Calibration of_another_device(other);
  EXPECT_THROW(lsfm::calibrate_edges(of_another_device, request, host), std::invalid_argument);
  EXPECT_EQ(calls, 0);
  EXPECT_TRUE(calibration.entries().empty());
}

// Without a device mode cuda runs on the CPU, and on one an image smaller than the kernel does: the timer of this
// machine has to refuse both.
TEST(CalibrateEdges, TheMachineTimerRefusesAPathThatDidNotRunOnTheDevice) {
  constexpr int kNoSuchDevice = 1000;
  const CalibrationHost host = lsfm::machine_calibration_host();
  try {
    static_cast<void>(host.time_edges(EdgeCalibrationSpec::kSobel, cv::Size(64, 48), 1, kNoSuchDevice));
    FAIL() << "the timer accepted a CPU run as the GPU's";
  } catch (const std::runtime_error& e) {
    EXPECT_NE(std::string(e.what()).find("the GPU path did not run for edges.sobel.3 at 64x48"), std::string::npos)
        << e.what();
  }
}

TEST(CalibrateEdges, TheMachineTimerTimesEveryDefaultSourceOnADevice) {
  if (!lsfm::cuda_available(0)) {
    if (device_required()) FAIL() << "no usable CUDA device, and LSFM_REQUIRE_CUDA_DEVICE is set";
    GTEST_SKIP() << "no CUDA device";
  }
  const CalibrationHost host = lsfm::machine_calibration_host();
  for (const EdgeCalibrationSpec spec : lsfm::default_edge_calibration_specs()) {
    const CalibrationSample sample = host.time_edges(spec, cv::Size(160, 120), 1, 0);
    EXPECT_EQ(sample.pixels, 19200U) << lsfm::edge_operation(spec);
    EXPECT_GT(sample.cpu_ms, 0.0) << lsfm::edge_operation(spec);
    EXPECT_GT(sample.gpu_ms, 0.0) << lsfm::edge_operation(spec);
  }
}

TEST_F(CalibrateFixture, CalibrateCommandWritesTheEdgeSourcesItCouldTime) {
  const std::string path = (dir_ / "calibration.json").string();
  CalibrationHost host = edge_host();
  const std::vector<std::string> args = {"--sizes", "500x500,1000x1000,2000x1000"};
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command(args, out, err, host, environment_with(path)), 0) << err.str();
  EXPECT_NE(out.str().find("edges.sobel.3: the GPU wins from 1000000 pixels"), std::string::npos) << out.str();
  EXPECT_NE(out.str().find("edges.scharr.3: the GPU never wins"), std::string::npos) << out.str();
  const std::size_t all = lsfm::Calibration::load(path).entries().size();
  EXPECT_EQ(all, lsfm::default_calibration_specs().size() + 6);

  host.time_edges = [](EdgeCalibrationSpec spec, const cv::Size& size, int, int) {
    if (spec == EdgeCalibrationSpec::kLaplace && size.width == 2000) throw std::runtime_error("out of device memory");
    return stub_sample(size, false);
  };
  EXPECT_EQ(lsfm::run_calibrate_command(args, out, err, host, environment_with(path)), 1);
  EXPECT_NE(err.str().find("edges.sobel.3.laplace.3 is not in the calibration: out of device memory"),
            std::string::npos)
      << err.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path);
  EXPECT_EQ(loaded.entries().size(), all - 1);
  EXPECT_EQ(loaded.entries().count("edges.sobel.3.laplace.3"), 0U);
}

/// @brief One call of the stub's matching timer.
struct MatchingCall {
  int descriptor_size = 0;
  int count = 0;
  int repetitions = 0;
  int device = 0;
};

/// @brief `stub_host` with a matching timer whose GPU wins from 250 000 descriptor pairs on.
CalibrationHost matching_host(std::vector<MatchingCall>* calls = nullptr) {
  CalibrationHost host = stub_host();
  host.time_matching = [calls](int descriptor_size, int count, int repetitions, int device) {
    if (calls != nullptr) calls->push_back({descriptor_size, count, repetitions, device});
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(count) * static_cast<std::uint64_t>(count);
    sample.cpu_ms = static_cast<double>(sample.pixels) * 1e-6;
    sample.gpu_ms = sample.pixels >= 250000 ? sample.cpu_ms * 0.5 : sample.cpu_ms * 2.0;
    return sample;
  };
  return host;
}

class CalibrateMatching : public CalibrateFixture {
 protected:
  /// @brief Run the command with a matching timer and an output in the test's directory.
  int run(std::vector<std::string> args, const CalibrationHost& host) {
    args.insert(args.end(), {"--out", path()});
    out_.str("");
    err_.str("");
    return lsfm::run_calibrate_command(args, out_, err_, host, environment_with(""));
  }
  std::string path() const { return (dir_ / "calibration.json").string(); }
  std::ostringstream out_{};
  std::ostringstream err_{};
};

TEST_F(CalibrateMatching, DefaultsRunFromASmallFrameToSixteenMillionPairs) {
  EXPECT_EQ(lsfm::default_matching_counts(), (std::vector<int>{50, 100, 250, 500, 1000, 2000, 4000}));
  EXPECT_EQ(lsfm::kCalibrationDescriptorSize, 72);
  EXPECT_EQ(lsfm::kCalibrationNeighbors, 2);
  EXPECT_TRUE(CalibrationRequest().counts.empty());
}

TEST_F(CalibrateMatching, TheTimingsGiveTheCrossoverInPairs) {
  CalibrationRequest request;
  request.counts = {2000, 100, 500, 1000};
  const lsfm::Calibration calibration = lsfm::calibrate_matching(request, matching_host());

  EXPECT_EQ(calibration.device().name, "Stub GPU");
  ASSERT_EQ(calibration.entries().size(), 1U);
  EXPECT_EQ(calibration.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
  const auto& samples = calibration.entries().at("match.l2.72").samples;
  ASSERT_EQ(samples.size(), 4U);
  EXPECT_EQ(samples.front().pixels, 10000U);
  EXPECT_EQ(samples.back().pixels, 4000000U);
  EXPECT_EQ(calibration.min_pixels("match.l2.72"), std::optional<std::uint64_t>(lsfm::find_crossover(samples)));
}

TEST_F(CalibrateMatching, TheTimerGetsTheDescriptorTheCountsAndTheRequest) {
  std::vector<MatchingCall> calls;
  CalibrationRequest request;
  request.repetitions = 3;
  static_cast<void>(lsfm::calibrate_matching(request, matching_host(&calls)));

  const std::vector<int> counts = lsfm::default_matching_counts();
  ASSERT_EQ(calls.size(), counts.size());
  for (std::size_t i = 0; i < calls.size(); ++i) {
    EXPECT_EQ(calls[i].descriptor_size, 72);
    EXPECT_EQ(calls[i].count, counts[i]);
    EXPECT_EQ(calls[i].repetitions, 3);
    EXPECT_EQ(calls[i].device, 0);
  }
}

TEST_F(CalibrateMatching, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  std::vector<MatchingCall> calls;
  CalibrationRequest request;
  request.repetitions = 0;
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_matching(request, matching_host(&calls))), std::invalid_argument);
  request.repetitions = 3;
  for (const int bad : {0, -1, 100}) {
    request.counts = {100, bad};
    EXPECT_THROW(static_cast<void>(lsfm::calibrate_matching(request, matching_host(&calls))), std::invalid_argument);
  }
  EXPECT_TRUE(calls.empty());
}

TEST_F(CalibrateMatching, WithoutADeviceOrATimerNothingIsTimed) {
  std::vector<MatchingCall> calls;
  CalibrationRequest request;
  request.device = 3;
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_matching(request, matching_host(&calls))), std::runtime_error);
  EXPECT_TRUE(calls.empty());
  request.device = 0;
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_matching(request, stub_host())), std::invalid_argument);
}

TEST_F(CalibrateMatching, TheMachineTimerTimesBothPathsOrSaysThatTheGpuDidNotRun) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  ASSERT_TRUE(host.time_matching);
  if (lsfm::cuda_available(0)) {
    const CalibrationSample sample = host.time_matching(lsfm::kCalibrationDescriptorSize, 20, 1, 0);
    EXPECT_EQ(sample.pixels, 400U);
    EXPECT_GT(sample.cpu_ms, 0.0);
    EXPECT_GT(sample.gpu_ms, 0.0);
  } else {
    try {
      static_cast<void>(host.time_matching(lsfm::kCalibrationDescriptorSize, 20, 1, 0));
      FAIL() << "a GPU time was reported on a machine without a device";
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("the GPU path did not run for match.l2.72"), std::string::npos)
          << error.what();
    }
  }
}

TEST_F(CalibrateMatching, TheCommandWritesItNextToTheOthersAndReportsPairs) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, matching_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("match.l2.72: the GPU wins from 250000 descriptor pairs\n"), std::string::npos)
      << out_.str();
  EXPECT_NE(out_.str().find("gradient.sobel.7: the GPU wins from 2000000 pixels\n"), std::string::npos) << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.entries().size(),
            lsfm::default_calibration_specs().size() + lsfm::default_frequency_calibration_specs().size() + 1);
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
  EXPECT_EQ(loaded.min_pixels("gradient.gaussian.7"), std::optional<std::uint64_t>(2000000));
}

TEST_F(CalibrateMatching, TheCountsOptionReachesTheTimer) {
  std::vector<MatchingCall> calls;
  EXPECT_EQ(run({"--counts", "10,20000", "--repetitions", "3"}, matching_host(&calls)), 0) << err_.str();
  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0].count, 10);
  EXPECT_EQ(calls[1].count, 20000);
  EXPECT_EQ(calls[0].repetitions, 3);
  EXPECT_EQ(lsfm::Calibration::load(path()).entries().at("match.l2.72").samples.back().pixels, 400000000U);
}

TEST_F(CalibrateMatching, BadCountsAreUsageErrors) {
  for (const std::string bad : {"", "0", "-1", "20001", "10,", ",10", "10,,20", "10x10", "ten"}) {
    std::vector<MatchingCall> calls;
    EXPECT_EQ(run({"--counts", bad}, matching_host(&calls)), 2) << bad;
    EXPECT_NE(err_.str().find("lsfm_gpu_calibrate: '" + bad + "' is not a list of descriptor counts"),
              std::string::npos)
        << err_.str();
    EXPECT_TRUE(calls.empty()) << bad;
  }
  std::ostringstream out;
  std::ostringstream err;
  EXPECT_EQ(lsfm::run_calibrate_command({"--counts"}, out, err, matching_host(), environment_with(path())), 2);
  EXPECT_FALSE(std::filesystem::exists(path()));
}

TEST_F(CalibrateMatching, ARepeatedCountIsAUsageErrorAndWritesNoFile) {
  std::vector<MatchingCall> calls;
  EXPECT_EQ(run({"--counts", "100,50,100"}, matching_host(&calls)), 2);
  EXPECT_NE(err_.str().find("holds a descriptor count twice"), std::string::npos) << err_.str();
  EXPECT_TRUE(calls.empty());
  EXPECT_FALSE(std::filesystem::exists(path()));
}

TEST_F(CalibrateMatching, AMatcherTheDeviceCannotRunLeavesTheOthersInTheFile) {
  CalibrationHost host = matching_host();
  host.time_matching = [](int, int, int, int) -> CalibrationSample { throw std::runtime_error("out of memory"); };
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, host), 1);
  EXPECT_NE(err_.str().find("match.l2.72 is not in the calibration: out of memory"), std::string::npos) << err_.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::nullopt);
  EXPECT_EQ(loaded.min_pixels("gradient.gaussian.7"), std::optional<std::uint64_t>(2000000));
}

TEST_F(CalibrateMatching, AMachineWithoutADeviceTimesNothingAndWritesNoFile) {
  std::vector<MatchingCall> calls;
  EXPECT_EQ(run({"--device", "5"}, matching_host(&calls)), 1);
  EXPECT_NE(err_.str().find("no usable CUDA device 5"), std::string::npos) << err_.str();
  EXPECT_TRUE(calls.empty());
  EXPECT_FALSE(std::filesystem::exists(path()));
}

/// @brief One call of the LBD timer.
struct LbdCall {
  std::string operation{};
  int count = 0;
  int repetitions = 0;
  int device = -1;
};

/// @brief `matching_host` with an LBD timer of 1000 sampled pixels per line, whose GPU wins from 500 lines on.
CalibrationHost lbd_host(std::vector<LbdCall>* calls = nullptr) {
  CalibrationHost host = matching_host();
  host.time_lbd = [calls](const lsfm::LbdSpec& spec, int count, int repetitions, int device) {
    if (calls != nullptr) calls->push_back({lsfm::lbd_operation(spec), count, repetitions, device});
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(count) * 1000U;
    sample.cpu_ms = static_cast<double>(count);
    sample.gpu_ms = count >= 500 ? sample.cpu_ms * 0.5 : sample.cpu_ms * 2.0;
    return sample;
  };
  return host;
}

using CalibrateLbd = CalibrateMatching;

TEST_F(CalibrateLbd, TheTimingsAreAddedToTheCalibrationInSampledPixels) {
  lsfm::Calibration calibration(stub_device());
  calibration.set_samples("gradient.sobel.3", {{1000, 1.0, 2.0}});
  CalibrationRequest request;
  request.counts = {2000, 100, 500};
  lsfm::calibrate_lbd(calibration, request, lbd_host());

  EXPECT_EQ(calibration.entries().size(), 2U);
  EXPECT_EQ(calibration.min_pixels("lbd.9x7"), std::optional<std::uint64_t>(500000));
  const auto& samples = calibration.entries().at("lbd.9x7").samples;
  ASSERT_EQ(samples.size(), 3U);
  EXPECT_EQ(samples.front().pixels, 100000U);
  EXPECT_EQ(samples.back().pixels, 2000000U);
}

TEST_F(CalibrateLbd, TheTimerGetsTheDefaultRegionTheCountsAndTheRequest) {
  std::vector<LbdCall> calls;
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 3;
  lsfm::calibrate_lbd(calibration, request, lbd_host(&calls));

  const std::vector<int> counts = lsfm::default_matching_counts();
  ASSERT_EQ(calls.size(), counts.size());
  for (std::size_t i = 0; i < calls.size(); ++i) {
    EXPECT_EQ(calls[i].operation, "lbd.9x7");
    EXPECT_EQ(calls[i].count, counts[i]);
    EXPECT_EQ(calls[i].repetitions, 3);
    EXPECT_EQ(calls[i].device, 0);
  }
}

TEST_F(CalibrateLbd, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  std::vector<LbdCall> calls;
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 0;
  EXPECT_THROW(lsfm::calibrate_lbd(calibration, request, lbd_host(&calls)), std::invalid_argument);
  request.repetitions = 3;
  for (const int bad : {0, -1, 100}) {
    request.counts = {100, bad};
    EXPECT_THROW(lsfm::calibrate_lbd(calibration, request, lbd_host(&calls)), std::invalid_argument);
  }
  request.counts = {100};
  EXPECT_THROW(lsfm::calibrate_lbd(calibration, request, matching_host()), std::invalid_argument);
  CudaDevice other = stub_device();
  other.name = "Another GPU";
  lsfm::Calibration of_another(other);
  EXPECT_THROW(lsfm::calibrate_lbd(of_another, request, lbd_host(&calls)), std::invalid_argument);
  request.device = 3;
  EXPECT_THROW(lsfm::calibrate_lbd(calibration, request, lbd_host(&calls)), std::runtime_error);
  EXPECT_TRUE(calls.empty());
  EXPECT_TRUE(calibration.entries().empty());
}

TEST_F(CalibrateLbd, TheMachineTimerTimesBothPathsOrSaysThatTheGpuDidNotRun) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  ASSERT_TRUE(host.time_lbd);
  if (lsfm::cuda_available(0)) {
    const CalibrationSample few = host.time_lbd(lsfm::LbdSpec(), 20, 1, 0);
    const CalibrationSample more = host.time_lbd(lsfm::LbdSpec(), 21, 1, 0);
    // Lines of 20 to 180 pixels and 63 rows, the first ones the same for every count.
    EXPECT_GE(few.pixels, 20U * 19U * 63U);
    EXPECT_LE(few.pixels, 20U * 180U * 63U);
    EXPECT_GT(more.pixels, few.pixels);
    EXPECT_GT(few.cpu_ms, 0.0);
    EXPECT_GT(few.gpu_ms, 0.0);
  } else {
    try {
      static_cast<void>(host.time_lbd(lsfm::LbdSpec(), 20, 1, 0));
      FAIL() << "a GPU time was reported on a machine without a device";
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("the GPU path did not run for lbd.9x7 at 20 lines"), std::string::npos)
          << error.what();
    }
  }
}

TEST_F(CalibrateLbd, TheCommandWritesItNextToTheOthersAndReportsSampledPixels) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, lbd_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("lbd.9x7: the GPU wins from 500000 sampled pixels\n"), std::string::npos) << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.entries().size(),
            lsfm::default_calibration_specs().size() + lsfm::default_frequency_calibration_specs().size() + 2);
  EXPECT_EQ(loaded.min_pixels("lbd.9x7"), std::optional<std::uint64_t>(500000));
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
}

TEST_F(CalibrateLbd, TheCountsOptionReachesTheTimer) {
  std::vector<LbdCall> calls;
  EXPECT_EQ(run({"--counts", "10,20000", "--repetitions", "3"}, lbd_host(&calls)), 0) << err_.str();
  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0].count, 10);
  EXPECT_EQ(calls[1].count, 20000);
  EXPECT_EQ(calls[1].repetitions, 3);
}

TEST_F(CalibrateLbd, ADescriptorTheDeviceCannotComputeLeavesTheOthersInTheFile) {
  CalibrationHost host = lbd_host();
  host.time_lbd = [](const lsfm::LbdSpec&, int, int, int) -> CalibrationSample {
    throw std::runtime_error("out of memory");
  };
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, host), 1);
  EXPECT_NE(err_.str().find("lbd.9x7 is not in the calibration: out of memory"), std::string::npos) << err_.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("lbd.9x7"), std::nullopt);
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
}

/// @brief One call of the left-right timer.
struct LrCall {
  lsfm::LrSpec spec{};
  int count = 0;
  int repetitions = 0;
  int device = -1;
};

/// @brief `matching_host` with a left-right timer of 1000 sampled positions per line, whose GPU wins from 500 lines on.
CalibrationHost lr_host(std::vector<LrCall>* calls = nullptr) {
  CalibrationHost host = matching_host();
  host.time_lr = [calls](const lsfm::LrSpec& spec, int count, int repetitions, int device) {
    if (calls != nullptr) calls->push_back({spec, count, repetitions, device});
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(count) * 1000U;
    sample.cpu_ms = static_cast<double>(count);
    sample.gpu_ms = count >= 500 ? sample.cpu_ms * 0.5 : sample.cpu_ms * 2.0;
    return sample;
  };
  return host;
}

using CalibrateLrDescriptor = CalibrateMatching;

TEST_F(CalibrateLrDescriptor, TheTimingsAreAddedToTheCalibrationInSampledPositions) {
  lsfm::Calibration calibration(stub_device());
  calibration.set_samples("gradient.sobel.3", {{1000, 1.0, 2.0}});
  CalibrationRequest request;
  request.counts = {2000, 100, 500};
  lsfm::calibrate_lr(calibration, request, lr_host());

  EXPECT_EQ(calibration.entries().size(), 2U);
  EXPECT_EQ(calibration.min_pixels("lr.grad_img"), std::optional<std::uint64_t>(500000));
  const auto& samples = calibration.entries().at("lr.grad_img").samples;
  ASSERT_EQ(samples.size(), 3U);
  EXPECT_EQ(samples.front().pixels, 100000U);
  EXPECT_EQ(samples.back().pixels, 2000000U);
}

TEST_F(CalibrateLrDescriptor, TheTimerGetsTheDefaultSpecTheCountsAndTheRequest) {
  std::vector<LrCall> calls;
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 3;
  lsfm::calibrate_lr(calibration, request, lr_host(&calls));

  const std::vector<int> counts = lsfm::default_matching_counts();
  ASSERT_EQ(calls.size(), counts.size());
  for (std::size_t i = 0; i < calls.size(); ++i) {
    EXPECT_EQ(calls[i].spec.pos, lsfm::LrSpec().pos);
    EXPECT_EQ(calls[i].spec.step_dir, lsfm::LrSpec().step_dir);
    EXPECT_EQ(calls[i].spec.lstep, lsfm::LrSpec().lstep);
    EXPECT_EQ(calls[i].count, counts[i]);
    EXPECT_EQ(calls[i].repetitions, 3);
    EXPECT_EQ(calls[i].device, 0);
  }
}

TEST_F(CalibrateLrDescriptor, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  std::vector<LrCall> calls;
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 0;
  EXPECT_THROW(lsfm::calibrate_lr(calibration, request, lr_host(&calls)), std::invalid_argument);
  request.repetitions = 3;
  for (const int bad : {0, -1, 100}) {
    request.counts = {100, bad};
    EXPECT_THROW(lsfm::calibrate_lr(calibration, request, lr_host(&calls)), std::invalid_argument);
  }
  request.counts = {100};
  EXPECT_THROW(lsfm::calibrate_lr(calibration, request, matching_host()), std::invalid_argument);
  CudaDevice other = stub_device();
  other.name = "Another GPU";
  lsfm::Calibration of_another(other);
  EXPECT_THROW(lsfm::calibrate_lr(of_another, request, lr_host(&calls)), std::invalid_argument);
  request.device = 3;
  EXPECT_THROW(lsfm::calibrate_lr(calibration, request, lr_host(&calls)), std::runtime_error);
  EXPECT_TRUE(calls.empty());
  EXPECT_TRUE(calibration.entries().empty());
}

TEST_F(CalibrateLrDescriptor, TheMachineTimerTimesBothPathsOrSaysThatTheGpuDidNotRun) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  ASSERT_TRUE(host.time_lr);
  if (lsfm::cuda_available(0)) {
    const CalibrationSample few = host.time_lr(lsfm::LrSpec(), 20, 1, 0);
    const CalibrationSample more = host.time_lr(lsfm::LrSpec(), 21, 1, 0);
    // Lines of 20 to 180 pixels and 4 rows, the first ones the same for every count.
    EXPECT_GE(few.pixels, 20U * 19U * 4U);
    EXPECT_LE(few.pixels, 20U * 180U * 4U);
    EXPECT_GT(more.pixels, few.pixels);
    EXPECT_GT(few.cpu_ms, 0.0);
    EXPECT_GT(few.gpu_ms, 0.0);
  } else {
    try {
      static_cast<void>(host.time_lr(lsfm::LrSpec(), 20, 1, 0));
      FAIL() << "a GPU time was reported on a machine without a device";
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("the GPU path did not run for lr.grad_img at 20 lines"),
                std::string::npos)
          << error.what();
    }
  }
}

TEST_F(CalibrateLrDescriptor, TheCommandWritesItNextToTheOthersAndReportsSampledPositions) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, lr_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("lr.grad_img: the GPU wins from 500000 sampled positions\n"), std::string::npos)
      << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.entries().size(),
            lsfm::default_calibration_specs().size() + lsfm::default_frequency_calibration_specs().size() + 2);
  EXPECT_EQ(loaded.min_pixels("lr.grad_img"), std::optional<std::uint64_t>(500000));
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
}

TEST_F(CalibrateLrDescriptor, TheCountsOptionReachesTheTimer) {
  std::vector<LrCall> calls;
  EXPECT_EQ(run({"--counts", "10,20000", "--repetitions", "3"}, lr_host(&calls)), 0) << err_.str();
  ASSERT_EQ(calls.size(), 2U);
  EXPECT_EQ(calls[0].count, 10);
  EXPECT_EQ(calls[1].count, 20000);
  EXPECT_EQ(calls[1].repetitions, 3);
}

TEST_F(CalibrateLrDescriptor, ADescriptorTheDeviceCannotComputeLeavesTheOthersInTheFile) {
  CalibrationHost host = lr_host();
  host.time_lr = [](const lsfm::LrSpec&, int, int, int) -> CalibrationSample {
    throw std::runtime_error("out of memory");
  };
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, host), 1);
  EXPECT_NE(err_.str().find("lr.grad_img is not in the calibration: out of memory"), std::string::npos) << err_.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("lr.grad_img"), std::nullopt);
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
}

/// @brief One call of the line chain detector's timer.
struct LsdChainsCall {
  cv::Size size{};
  int repetitions = 0;
  int device = -1;
};

/// @brief One call of the timer of a line filter or a line matcher.
template <class Spec>
struct LinePairCall {
  Spec spec{};
  int count = 0;
  int repetitions = 0;
  int device = -1;
};

/// @brief `matching_host` with a timer of the line chain detector whose GPU wins from 1 000 000 pixels on.
CalibrationHost lsd_chains_host(std::vector<LsdChainsCall>* calls = nullptr) {
  CalibrationHost host = matching_host();
  host.time_lsd_chains = [calls](const cv::Size& size, int repetitions, int device) {
    if (calls != nullptr) calls->push_back({size, repetitions, device});
    return stub_sample(size, false);
  };
  return host;
}

using CalibrateLsdChains = CalibrateMatching;

TEST_F(CalibrateLsdChains, TheTimingsAreAddedToTheCalibrationInPixels) {
  std::vector<LsdChainsCall> calls;
  lsfm::Calibration calibration(stub_device());
  calibration.set_samples("gradient.sobel.3", {{1000, 1.0, 2.0}});
  CalibrationRequest request;
  request.sizes = {cv::Size(2000, 1000), cv::Size(500, 500), cv::Size(1000, 1000)};
  request.repetitions = 3;
  lsfm::calibrate_lsd_chains(calibration, request, lsd_chains_host(&calls));

  EXPECT_EQ(calibration.entries().size(), 2U);
  EXPECT_EQ(calibration.min_pixels("lsd.chains"), std::optional<std::uint64_t>(1000000));
  ASSERT_EQ(calls.size(), 3U);
  for (std::size_t i = 0; i < calls.size(); ++i) {
    EXPECT_EQ(calls[i].size, request.sizes[i]);
    EXPECT_EQ(calls[i].repetitions, 3);
    EXPECT_EQ(calls[i].device, 0);
  }

  calls.clear();
  request.sizes.clear();
  lsfm::calibrate_lsd_chains(calibration, request, lsd_chains_host(&calls));
  EXPECT_EQ(calls.size(), lsfm::default_calibration_sizes().size());
}

TEST_F(CalibrateLsdChains, TheImageHasLinesUnderWeakNoise) {
  const cv::Mat image = lsfm::detail::stroke_image(cv::Size(640, 480));
  ASSERT_EQ(image.type(), CV_8UC1);
  EXPECT_EQ(cv::norm(image, lsfm::detail::stroke_image(cv::Size(640, 480)), cv::NORM_INF), 0.0);

  // The ground is 128 and the noise adds up to 8. Without it the CPU path is much faster and the crossover too high.
  cv::Mat ground;
  cv::inRange(image, cv::Scalar(128), cv::Scalar(136), ground);
  EXPECT_GT(cv::countNonZero(ground), static_cast<int>(image.total() / 2));
  cv::Scalar mean;
  cv::Scalar deviation;
  cv::meanStdDev(image, mean, deviation, ground);
  EXPECT_GT(deviation[0], 2.0);
  EXPECT_LT(deviation[0], 3.0);

  lsfm::BackendPolicy policy;
  policy.mode = lsfm::BackendMode::kCpu;
  lsfm::LsdChains<float> detector(policy);
  detector.detect(image);
  EXPECT_GT(detector.lineSegments().size(), 100U);
}

TEST_F(CalibrateLsdChains, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  std::vector<LsdChainsCall> calls;
  const CalibrationHost host = lsd_chains_host(&calls);
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 0;
  EXPECT_THROW(lsfm::calibrate_lsd_chains(calibration, request, host), std::invalid_argument);
  request.repetitions = 3;
  request.sizes = {cv::Size(100, 200), cv::Size(200, 100)};
  EXPECT_THROW(lsfm::calibrate_lsd_chains(calibration, request, host), std::invalid_argument);
  request.sizes = {cv::Size(100, 200)};
  EXPECT_THROW(lsfm::calibrate_lsd_chains(calibration, request, matching_host()), std::invalid_argument);
  CudaDevice other = stub_device();
  other.name = "Another GPU";
  lsfm::Calibration of_another(other);
  EXPECT_THROW(lsfm::calibrate_lsd_chains(of_another, request, host), std::invalid_argument);
  request.device = 3;
  EXPECT_THROW(lsfm::calibrate_lsd_chains(calibration, request, host), std::runtime_error);
  EXPECT_TRUE(calls.empty());
  EXPECT_TRUE(calibration.entries().empty());
}

TEST_F(CalibrateLsdChains, TheMachineTimerTimesBothPathsOrSaysThatTheGpuDidNotRun) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  ASSERT_TRUE(host.time_lsd_chains);
  if (lsfm::cuda_available(0)) {
    const CalibrationSample sample = host.time_lsd_chains(cv::Size(320, 240), 1, 0);
    EXPECT_EQ(sample.pixels, 76800U);
    EXPECT_GT(sample.cpu_ms, 0.0);
    EXPECT_GT(sample.gpu_ms, 0.0);
  } else {
    try {
      static_cast<void>(host.time_lsd_chains(cv::Size(320, 240), 1, 0));
      FAIL() << "a GPU time was reported on a machine without a device";
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("the GPU path did not run for lsd.chains at 320x240"), std::string::npos)
          << error.what();
    }
  }
}

using StereoCalls = std::vector<LinePairCall<lsfm::StereoFilterSpec>>;
using MotionCalls = std::vector<LinePairCall<lsfm::MotionFilterSpec>>;

/// @brief A timer of a line filter or a line matcher whose GPU wins from `wins_from` lines per side on.
template <class Spec>
auto line_pair_timer(std::vector<LinePairCall<Spec>>* calls, int wins_from) {
  return [calls, wins_from](const Spec& spec, int count, int repetitions, int device) {
    if (calls != nullptr) calls->push_back({spec, count, repetitions, device});
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(count) * static_cast<std::uint64_t>(count);
    sample.cpu_ms = static_cast<double>(count);
    sample.gpu_ms = count >= wins_from ? sample.cpu_ms * 0.5 : sample.cpu_ms * 2.0;
    return sample;
  };
}

/// @brief `matching_host` with a timer for each line filter: the GPU wins the stereo one from 500 lines per side on
/// and the motion one from 1000 on.
CalibrationHost filter_host(StereoCalls* stereo = nullptr, MotionCalls* motion = nullptr) {
  CalibrationHost host = matching_host();
  host.time_stereo_filter = line_pair_timer(stereo, 500);
  host.time_motion_filter = line_pair_timer(motion, 1000);
  return host;
}

using CalibrateLineFilters = CalibrateMatching;

TEST_F(CalibrateLineFilters, TheTimingsAreAddedToTheCalibrationInLinePairs) {
  lsfm::Calibration calibration(stub_device());
  calibration.set_samples("gradient.sobel.3", {{1000, 1.0, 2.0}});
  CalibrationRequest request;
  request.counts = {2000, 100, 1000, 500};
  lsfm::calibrate_stereo_filter(calibration, request, filter_host());
  lsfm::calibrate_motion_filter(calibration, request, filter_host());

  EXPECT_EQ(calibration.entries().size(), 3U);
  EXPECT_EQ(calibration.min_pixels("filter.stereo"), std::optional<std::uint64_t>(250000));
  EXPECT_EQ(calibration.min_pixels("filter.motion"), std::optional<std::uint64_t>(1000000));
  EXPECT_EQ(calibration.entries().at("filter.stereo").samples.size(), 4U);
}

TEST_F(CalibrateLineFilters, TheTimersGetTheDefaultSpecsTheCountsAndTheRequest) {
  StereoCalls stereo;
  MotionCalls motion;
  lsfm::Calibration calibration(stub_device());
  CalibrationRequest request;
  request.repetitions = 3;
  lsfm::calibrate_stereo_filter(calibration, request, filter_host(&stereo, &motion));
  lsfm::calibrate_motion_filter(calibration, request, filter_host(&stereo, &motion));

  const std::vector<int> counts = lsfm::default_matching_counts();
  ASSERT_EQ(stereo.size(), counts.size());
  ASSERT_EQ(motion.size(), counts.size());
  for (std::size_t i = 0; i < counts.size(); ++i) {
    EXPECT_EQ(stereo[i].spec.height, 1080);
    EXPECT_EQ(stereo[i].spec.max_disparity, 10000.0F);
    EXPECT_EQ(stereo[i].spec.angle_th, 45.0F);
    EXPECT_EQ(stereo[i].spec.min_y_overlap, 0.5F);
    EXPECT_EQ(motion[i].spec.width, 1920);
    EXPECT_EQ(motion[i].spec.height, 1080);
    EXPECT_EQ(motion[i].spec.angle_th, 5.0F);
    for (const auto& [count, repetitions, device] :
         {std::make_tuple(stereo[i].count, stereo[i].repetitions, stereo[i].device),
          std::make_tuple(motion[i].count, motion[i].repetitions, motion[i].device)}) {
      EXPECT_EQ(count, counts[i]);
      EXPECT_EQ(repetitions, 3);
      EXPECT_EQ(device, 0);
    }
  }
}

TEST_F(CalibrateLineFilters, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  StereoCalls stereo;
  MotionCalls motion;
  for (const auto& calibrate : {lsfm::calibrate_stereo_filter, lsfm::calibrate_motion_filter}) {
    lsfm::Calibration calibration(stub_device());
    CalibrationRequest request;
    request.repetitions = 0;
    EXPECT_THROW(calibrate(calibration, request, filter_host(&stereo, &motion)), std::invalid_argument);
    request.repetitions = 3;
    for (const int bad : {0, -1, 100}) {
      request.counts = {100, bad};
      EXPECT_THROW(calibrate(calibration, request, filter_host(&stereo, &motion)), std::invalid_argument);
    }
    request.counts = {100};
    EXPECT_THROW(calibrate(calibration, request, matching_host()), std::invalid_argument);
    CudaDevice other = stub_device();
    other.name = "Another GPU";
    lsfm::Calibration of_another(other);
    EXPECT_THROW(calibrate(of_another, request, filter_host(&stereo, &motion)), std::invalid_argument);
    request.device = 3;
    EXPECT_THROW(calibrate(calibration, request, filter_host(&stereo, &motion)), std::runtime_error);
    EXPECT_TRUE(calibration.entries().empty());
  }
  EXPECT_TRUE(stereo.empty());
  EXPECT_TRUE(motion.empty());
}

TEST_F(CalibrateLineFilters, TheMachineTimersTimeBothPathsOrSayThatTheGpuDidNotRun) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  ASSERT_TRUE(host.time_stereo_filter);
  ASSERT_TRUE(host.time_motion_filter);
  lsfm::StereoFilterSpec stereo;
  stereo.height = lsfm::kCalibrationLineImageHeight;
  lsfm::MotionFilterSpec motion;
  motion.width = lsfm::kCalibrationLineImageWidth;
  motion.height = lsfm::kCalibrationLineImageHeight;
  const std::vector<std::pair<std::string, std::function<CalibrationSample()>>> timers{
      {"filter.stereo", [&] { return host.time_stereo_filter(stereo, 20, 1, 0); }},
      {"filter.motion", [&] { return host.time_motion_filter(motion, 20, 1, 0); }}};
  for (const auto& [operation, time] : timers) {
    if (lsfm::cuda_available(0)) {
      const CalibrationSample sample = time();
      EXPECT_EQ(sample.pixels, 400U);
      EXPECT_GT(sample.cpu_ms, 0.0);
      EXPECT_GT(sample.gpu_ms, 0.0);
      continue;
    }
    try {
      static_cast<void>(time());
      FAIL() << "a GPU time was reported on a machine without a device";
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("the GPU path did not run for " + operation + " at 20 lines per side"),
                std::string::npos)
          << error.what();
    }
  }
}

TEST_F(CalibrateLsdChains, TheCommandWritesItNextToTheOthers) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, lsd_chains_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("lsd.chains: the GPU wins from 2000000 pixels\n"), std::string::npos) << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.entries().size(),
            lsfm::default_calibration_specs().size() + lsfm::default_frequency_calibration_specs().size() + 2);
  EXPECT_EQ(loaded.min_pixels("lsd.chains"), std::optional<std::uint64_t>(2000000));
}

TEST_F(CalibrateLsdChains, ADetectorTheDeviceCannotRunLeavesTheOthersInTheFile) {
  CalibrationHost host = lsd_chains_host();
  host.time_lsd_chains = [](const cv::Size&, int, int) -> CalibrationSample {
    throw std::runtime_error("out of memory");
  };
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, host), 1);
  EXPECT_NE(err_.str().find("lsd.chains is not in the calibration: out of memory"), std::string::npos) << err_.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("lsd.chains"), std::nullopt);
  EXPECT_EQ(loaded.min_pixels("match.l2.72"), std::optional<std::uint64_t>(250000));
}

TEST_F(CalibrateLineFilters, TheCommandWritesThemNextToTheOthersAndReportsLinePairs) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, filter_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("filter.stereo: the GPU wins from 250000 line pairs\n"), std::string::npos) << out_.str();
  EXPECT_NE(out_.str().find("filter.motion: the GPU wins from 1000000 line pairs\n"), std::string::npos) << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.entries().size(),
            lsfm::default_calibration_specs().size() + lsfm::default_frequency_calibration_specs().size() + 3);
  EXPECT_EQ(loaded.min_pixels("filter.stereo"), std::optional<std::uint64_t>(250000));
  EXPECT_EQ(loaded.min_pixels("filter.motion"), std::optional<std::uint64_t>(1000000));
}

TEST_F(CalibrateLineFilters, AFilterTheDeviceCannotRunLeavesTheOthersInTheFile) {
  CalibrationHost host = filter_host();
  host.time_stereo_filter = [](const lsfm::StereoFilterSpec&, int, int, int) -> CalibrationSample {
    throw std::runtime_error("out of memory");
  };
  EXPECT_EQ(run({"--counts", "10,20000"}, host), 1);
  EXPECT_NE(err_.str().find("filter.stereo is not in the calibration: out of memory"), std::string::npos) << err_.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("filter.stereo"), std::nullopt);
  EXPECT_EQ(loaded.min_pixels("filter.motion"), std::optional<std::uint64_t>(400000000));
}

using StereoMatcherCalls = std::vector<LinePairCall<lsfm::StereoMatcherSpec>>;
using MotionMatcherCalls = std::vector<LinePairCall<lsfm::MotionMatcherSpec>>;

/// @brief `matching_host` with a timer for each line matcher: the GPU wins the stereo one from 250 lines per side on
/// and the motion one from 500 on.
CalibrationHost matcher_host(StereoMatcherCalls* stereo = nullptr, MotionMatcherCalls* motion = nullptr) {
  CalibrationHost host = matching_host();
  host.time_stereo_matcher = line_pair_timer(stereo, 250);
  host.time_motion_matcher = line_pair_timer(motion, 500);
  return host;
}

using CalibrateLineMatchers = CalibrateMatching;

TEST_F(CalibrateLineMatchers, TheTimersGetTheDefaultSpecsTheCountsAndTheRequest) {
  StereoMatcherCalls stereo;
  MotionMatcherCalls motion;
  lsfm::Calibration calibration(stub_device());
  calibration.set_samples("filter.stereo", {{1000, 1.0, 2.0}});
  CalibrationRequest request;
  request.repetitions = 3;
  lsfm::calibrate_stereo_matcher(calibration, request, matcher_host(&stereo, &motion));
  lsfm::calibrate_motion_matcher(calibration, request, matcher_host(&stereo, &motion));

  EXPECT_EQ(calibration.entries().size(), 3U);
  EXPECT_EQ(calibration.min_pixels("match.stereo"), std::optional<std::uint64_t>(62500));
  EXPECT_EQ(calibration.min_pixels("match.motion"), std::optional<std::uint64_t>(250000));
  const std::vector<int> counts = lsfm::default_matching_counts();
  ASSERT_EQ(stereo.size(), counts.size());
  ASSERT_EQ(motion.size(), counts.size());
  for (std::size_t i = 0; i < counts.size(); ++i) {
    EXPECT_EQ(stereo[i].spec.filter.height, 1080);
    EXPECT_EQ(stereo[i].spec.filter.angle_th, 5.0F);
    EXPECT_EQ(motion[i].spec.filter.width, 1920);
    EXPECT_EQ(motion[i].spec.filter.height, 1080);
    EXPECT_EQ(motion[i].spec.filter.max_distance, 1000.0F);
    for (const auto& [count, repetitions, device] :
         {std::make_tuple(stereo[i].count, stereo[i].repetitions, stereo[i].device),
          std::make_tuple(motion[i].count, motion[i].repetitions, motion[i].device)}) {
      EXPECT_EQ(count, counts[i]);
      EXPECT_EQ(repetitions, 3);
      EXPECT_EQ(device, 0);
    }
  }
}

TEST_F(CalibrateLineMatchers, BadRequestsAreRefusedBeforeAnythingIsTimed) {
  StereoMatcherCalls stereo;
  MotionMatcherCalls motion;
  for (const auto& calibrate : {lsfm::calibrate_stereo_matcher, lsfm::calibrate_motion_matcher}) {
    lsfm::Calibration calibration(stub_device());
    CalibrationRequest request;
    request.repetitions = 0;
    EXPECT_THROW(calibrate(calibration, request, matcher_host(&stereo, &motion)), std::invalid_argument);
    request.repetitions = 3;
    request.counts = {100, 0};
    EXPECT_THROW(calibrate(calibration, request, matcher_host(&stereo, &motion)), std::invalid_argument);
    request.counts = {100};
    EXPECT_THROW(calibrate(calibration, request, matching_host()), std::invalid_argument);
    request.device = 3;
    EXPECT_THROW(calibrate(calibration, request, matcher_host(&stereo, &motion)), std::runtime_error);
    EXPECT_TRUE(calibration.entries().empty());
  }
  EXPECT_TRUE(stereo.empty());
  EXPECT_TRUE(motion.empty());
}

TEST_F(CalibrateLineMatchers, TheLinesOfTheTwoViewsArePartners) {
  constexpr int kLines = 200;
  const cv::Size size(lsfm::kCalibrationLineImageWidth, lsfm::kCalibrationLineImageHeight);
  const lsfm::detail::LineViews views = lsfm::detail::line_views(kLines, size);
  for (const auto& images : views.images) EXPECT_EQ(images.gx.size(), size);

  lsfm::BackendPolicy cpu;
  cpu.mode = lsfm::BackendMode::kCpu;
  lsfm::StereoMatcherSpec stereo;
  stereo.filter.height = size.height;
  lsfm::MotionMatcherSpec motion;
  motion.filter.width = size.width;
  motion.filter.height = size.height;
  lsfm::SwitchedStereoLineMatcher stereo_matcher(stereo, cpu);
  lsfm::SwitchedMotionLineMatcher motion_matcher(motion, cpu);
  const auto partners = [](const lsfm::LineMatches& matches) {
    return std::count_if(matches.begin(), matches.end(),
                         [](const auto& match) { return match.queryIdx == match.matchIdx; });
  };
  EXPECT_GT(partners(stereo_matcher.match(views.images[0], views.lines[0], views.images[1], views.lines[1])),
            kLines * 9 / 10);
  EXPECT_GT(
      partners(motion_matcher.match(views.images[0], views.lines[0], views.images[1], views.lines[1], views.movement)),
      kLines * 8 / 10);
}

TEST_F(CalibrateLineMatchers, TheMachineTimersTimeBothPathsOrSayThatTheGpuDidNotRun) {
  const CalibrationHost host = lsfm::machine_calibration_host();
  ASSERT_TRUE(host.time_stereo_matcher);
  ASSERT_TRUE(host.time_motion_matcher);
  lsfm::StereoMatcherSpec stereo;
  stereo.filter.height = lsfm::kCalibrationLineImageHeight;
  lsfm::MotionMatcherSpec motion;
  motion.filter.width = lsfm::kCalibrationLineImageWidth;
  motion.filter.height = lsfm::kCalibrationLineImageHeight;
  const std::vector<std::pair<std::string, std::function<CalibrationSample()>>> timers{
      {"match.stereo", [&] { return host.time_stereo_matcher(stereo, 20, 1, 0); }},
      {"match.motion", [&] { return host.time_motion_matcher(motion, 20, 1, 0); }}};
  for (const auto& [operation, time] : timers) {
    if (lsfm::cuda_available(0)) {
      const CalibrationSample sample = time();
      EXPECT_EQ(sample.pixels, 400U);
      EXPECT_GT(sample.cpu_ms, 0.0);
      EXPECT_GT(sample.gpu_ms, 0.0);
      continue;
    }
    try {
      static_cast<void>(time());
      FAIL() << "a GPU time was reported on a machine without a device";
    } catch (const std::runtime_error& error) {
      EXPECT_NE(std::string(error.what()).find("the GPU path did not run for " + operation + " at 20 lines per side"),
                std::string::npos)
          << error.what();
    }
  }
}

TEST_F(CalibrateLineMatchers, TheCommandWritesThemNextToTheOthersAndReportsLinePairs) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, matcher_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("match.stereo: the GPU wins from 62500 line pairs\n"), std::string::npos) << out_.str();
  EXPECT_NE(out_.str().find("match.motion: the GPU wins from 250000 line pairs\n"), std::string::npos) << out_.str();
  EXPECT_NE(out_.str().find("match.l2.72: the GPU wins from 250000 descriptor pairs\n"), std::string::npos)
      << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("match.stereo"), std::optional<std::uint64_t>(62500));
  EXPECT_EQ(loaded.min_pixels("match.motion"), std::optional<std::uint64_t>(250000));
}

TEST_F(CalibrateLineMatchers, AMatcherTheDeviceCannotRunLeavesTheOthersInTheFile) {
  CalibrationHost host = matcher_host();
  host.time_motion_matcher = [](const lsfm::MotionMatcherSpec&, int, int, int) -> CalibrationSample {
    throw std::runtime_error("out of memory");
  };
  EXPECT_EQ(run({"--counts", "100,1000"}, host), 1);
  EXPECT_NE(err_.str().find("match.motion is not in the calibration: out of memory"), std::string::npos) << err_.str();
  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.min_pixels("match.motion"), std::nullopt);
  EXPECT_EQ(loaded.min_pixels("match.stereo"), std::optional<std::uint64_t>(1000000));
}

}  // namespace
