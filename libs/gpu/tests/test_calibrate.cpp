/// @file test_calibrate.cpp
/// @brief Tests of the gradient and matching calibrations and of the command that runs them

#include <gpu/calibrate.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <sstream>

namespace {

using lsfm::CalibrationHost;
using lsfm::CalibrationRequest;
using lsfm::CalibrationSample;
using lsfm::CudaDevice;
using lsfm::GradientKind;
using lsfm::GradientSpec;

CudaDevice stub_device() {
  CudaDevice device;
  device.name = "Stub GPU";
  device.major = 8;
  device.minor = 6;
  device.total_memory = 1U << 30;
  device.compatible = true;
  return device;
}

/// @brief A host whose GPU wins from 1 000 000 pixels on, and a 3x3 Sobel whose GPU never wins.
CalibrationHost stub_host(int* calls = nullptr) {
  CalibrationHost host;
  host.device = [](int index) -> std::optional<CudaDevice> {
    if (index != 0) return std::nullopt;
    return stub_device();
  };
  host.time = [calls](const GradientSpec& spec, const cv::Size& size, int repetitions, int) {
    if (calls != nullptr) ++*calls;
    EXPECT_GE(repetitions, 1);
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(size.area());
    sample.cpu_ms = static_cast<double>(sample.pixels) * 1e-6;
    const bool never = spec.kind == GradientKind::kSobel && spec.kernel_size == 3;
    sample.gpu_ms =
        never ? sample.cpu_ms * 2.0 : (sample.pixels >= 1000000 ? sample.cpu_ms * 0.5 : sample.cpu_ms * 2.0);
    return sample;
  };
  return host;
}

lsfm::EnvironmentLookup environment_with(const std::string& calibration_path) {
  return [calibration_path](const std::string& name) -> std::optional<std::string> {
    if (name == "LSFM_CALIBRATION" && !calibration_path.empty()) return calibration_path;
    return std::nullopt;
  };
}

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
      {"--frobnicate", "1"}, {"--device"},        {"--device", "-1"},    {"--repetitions", "0"},
      {"--sizes", "10"},     {"--sizes", "0x10"}, {"--sizes", "10x10,"}, {"--repetitions", "3x"}};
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
  for (const int bad : {0, -1}) {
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
  EXPECT_THROW(static_cast<void>(lsfm::calibrate_matching(request, stub_host())), std::runtime_error);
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

TEST_F(CalibrateMatching, TheCommandWritesItNextToTheGradientsAndReportsPairs) {
  EXPECT_EQ(run({"--sizes", "500x500,2000x1000"}, matching_host()), 0) << err_.str();
  EXPECT_NE(out_.str().find("match.l2.72: the GPU wins from 250000 descriptor pairs\n"), std::string::npos)
      << out_.str();
  EXPECT_NE(out_.str().find("gradient.sobel.7: the GPU wins from 2000000 pixels\n"), std::string::npos) << out_.str();

  const lsfm::Calibration loaded = lsfm::Calibration::load(path());
  EXPECT_EQ(loaded.entries().size(), lsfm::default_calibration_specs().size() + 1);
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

TEST_F(CalibrateMatching, ARepeatedCountFailsAndWritesNoFile) {
  EXPECT_EQ(run({"--counts", "100,100"}, matching_host()), 1);
  EXPECT_NE(err_.str().find("two samples"), std::string::npos) << err_.str();
  EXPECT_FALSE(std::filesystem::exists(path()));
}

TEST_F(CalibrateMatching, AMachineWithoutADeviceTimesNothingAndWritesNoFile) {
  std::vector<MatchingCall> calls;
  EXPECT_EQ(run({"--device", "5"}, matching_host(&calls)), 1);
  EXPECT_NE(err_.str().find("no usable CUDA device 5"), std::string::npos) << err_.str();
  EXPECT_TRUE(calls.empty());
  EXPECT_FALSE(std::filesystem::exists(path()));
}

}  // namespace
