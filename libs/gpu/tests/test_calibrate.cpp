/// @file test_calibrate.cpp
/// @brief Tests of the gradient calibration and of the command that runs it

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
  EXPECT_LE(sizes.front().area(), 160000);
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

}  // namespace
