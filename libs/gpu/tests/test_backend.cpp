/// @file test_backend.cpp
/// @brief Tests of the backend policy and the choice it makes for one piece of work

#include <gpu/backend.hpp>
#include <gpu/calibration.hpp>
#include <gpu/once_warner.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <sstream>

namespace {

using lsfm::Backend;
using lsfm::BackendContext;
using lsfm::BackendMode;
using lsfm::BackendPolicy;
using lsfm::Workload;

constexpr std::uint64_t k1080p = 1920ULL * 1080ULL;

BackendPolicy policy(BackendMode mode, std::uint64_t min_pixels = lsfm::kDefaultMinPixels) {
  BackendPolicy result;
  result.mode = mode;
  result.min_pixels = min_pixels;
  return result;
}

BackendContext device() {
  BackendContext context;
  context.cuda_usable = true;
  return context;
}

Workload work(std::uint64_t pixels, bool on_device = false) {
  Workload result;
  result.operation = "gradient.sobel.3";
  result.pixels = pixels;
  result.on_device = on_device;
  return result;
}

TEST(ChooseBackend, CpuModeNeverUsesTheGpu) {
  const auto choice = lsfm::choose_backend(policy(BackendMode::kCpu), work(100000000ULL, true), device());
  EXPECT_EQ(choice.backend, Backend::kCpu);
  EXPECT_FALSE(choice.reason.empty());
}

TEST(ChooseBackend, AutoStaysOnTheCpuBelowMinPixels) {
  const auto below = lsfm::choose_backend(policy(BackendMode::kAuto, 4000000), work(k1080p), device());
  EXPECT_EQ(below.backend, Backend::kCpu);
  const auto at = lsfm::choose_backend(policy(BackendMode::kAuto, 4000000), work(4000000), device());
  EXPECT_EQ(at.backend, Backend::kCuda);
}

TEST(ChooseBackend, AutoUsesTheGpuForAnInputAlreadyOnIt) {
  const auto choice = lsfm::choose_backend(policy(BackendMode::kAuto), work(100, true), device());
  EXPECT_EQ(choice.backend, Backend::kCuda);
}

TEST(ChooseBackend, AutoWithoutADeviceIsTheCpu) {
  const BackendContext none;
  const auto large = lsfm::choose_backend(policy(BackendMode::kAuto, 0), work(100000000ULL, true), none);
  EXPECT_EQ(large.backend, Backend::kCpu);
}

TEST(ChooseBackend, CudaModeWithADeviceIsCuda) {
  const auto choice = lsfm::choose_backend(policy(BackendMode::kCuda), work(100), device());
  EXPECT_EQ(choice.backend, Backend::kCuda);
}

TEST(ChooseBackend, CudaModeWithoutADeviceFallsBackToTheCpu) {
  const BackendContext none;
  const auto choice = lsfm::choose_backend(policy(BackendMode::kCuda), work(100), none);
  EXPECT_EQ(choice.backend, Backend::kCpu);
  EXPECT_NE(choice.reason.find("unavailable"), std::string::npos) << choice.reason;
}

TEST(ChooseBackend, CudaWithoutDeviceWarnsOnce) {
  std::ostringstream out;
  lsfm::OnceWarner warner(out);
  BackendContext none;
  none.warner = &warner;
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kCuda), work(100), none).backend, Backend::kCpu);
  }
  const std::string text = out.str();
  EXPECT_NE(text.find("unavailable"), std::string::npos) << text;
  EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 1) << text;
}

TEST(ChooseBackend, AutoWithoutDeviceDoesNotWarn) {
  std::ostringstream out;
  lsfm::OnceWarner warner(out);
  BackendContext none;
  none.warner = &warner;
  EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kAuto), work(100000000ULL), none).backend, Backend::kCpu);
  EXPECT_TRUE(out.str().empty());
}

TEST(ChooseBackend, CalibrationOverridesMinPixels) {
  lsfm::Calibration calibration;
  calibration.set_samples("gradient.sobel.3", {{500000, 1.0, 2.0}, {1000000, 2.0, 1.0}, {4000000, 8.0, 3.0}});
  BackendContext context = device();
  context.calibration = &calibration;
  const BackendPolicy auto_policy = policy(BackendMode::kAuto, 4000000);

  Workload calibrated = work(1500000);
  EXPECT_EQ(lsfm::choose_backend(auto_policy, calibrated, context).backend, Backend::kCuda);
  calibrated.pixels = 999999;
  EXPECT_EQ(lsfm::choose_backend(auto_policy, calibrated, context).backend, Backend::kCpu);

  Workload other = work(1500000);
  other.operation = "gradient.scharr";
  EXPECT_EQ(lsfm::choose_backend(auto_policy, other, context).backend, Backend::kCpu);
  other.pixels = 4000000;
  EXPECT_EQ(lsfm::choose_backend(auto_policy, other, context).backend, Backend::kCuda);
}

TEST(ChooseBackend, AnOperationsOwnThreshold) {
  EXPECT_EQ(lsfm::default_min_pixels("gradient.sobel.3"), lsfm::kDefaultMinPixels);
  for (const char* const operation : {"filter.stereo", "filter.motion", "match.stereo", "match.motion"}) {
    SCOPED_TRACE(operation);
    const std::uint64_t own = lsfm::default_min_pixels(operation);
    ASSERT_NE(own, lsfm::kDefaultMinPixels);
    Workload pairs = work(own - 1);
    pairs.operation = operation;
    EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kAuto), pairs, device()).backend, Backend::kCpu);
    pairs.pixels = own;
    const auto at = lsfm::choose_backend(policy(BackendMode::kAuto), pairs, device());
    EXPECT_EQ(at.backend, Backend::kCuda);
    EXPECT_NE(at.reason.find("the operation's default threshold " + std::to_string(own)), std::string::npos)
        << at.reason;

    // A calibration and a changed min_pixels both go first.
    lsfm::Calibration calibration;
    calibration.set_samples(operation, {{2 * own, 2.0, 1.0}});
    BackendContext calibrated = device();
    calibrated.calibration = &calibration;
    EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kAuto), pairs, calibrated).backend, Backend::kCpu);
    pairs.pixels = 500;
    EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kAuto, 500), pairs, device()).backend, Backend::kCuda);
  }
}

TEST(ChooseBackend, ANeverCalibrationKeepsAnInputOnTheCpuButNotOneOnTheGpu) {
  lsfm::Calibration calibration;
  calibration.set_samples("gradient.sobel.3", {{500000, 1.0, 2.0}, {8000000, 5.0, 6.0}});
  BackendContext context = device();
  context.calibration = &calibration;
  const BackendPolicy auto_policy = policy(BackendMode::kAuto, 0);
  EXPECT_EQ(lsfm::choose_backend(auto_policy, work(100000000ULL), context).backend, Backend::kCpu);
  EXPECT_EQ(lsfm::choose_backend(auto_policy, work(100000000ULL, true), context).backend, Backend::kCuda);
}

TEST(ChooseBackend, CalibrationDoesNotChangeTheForcedModes) {
  lsfm::Calibration calibration;
  calibration.set_samples("gradient.sobel.3", {{500000, 1.0, 2.0}, {8000000, 5.0, 6.0}});
  BackendContext context = device();
  context.calibration = &calibration;
  EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kCuda), work(100), context).backend, Backend::kCuda);
  EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kCpu), work(100000000ULL), context).backend, Backend::kCpu);
}

TEST(ChooseBackend, TheDetectedContextOfAMachineWithoutADeviceIsTheCpu) {
  if (lsfm::cuda_device_count() > 0) GTEST_SKIP() << "this machine has a CUDA device";
  EXPECT_FALSE(lsfm::BackendContext::detect(policy(BackendMode::kAuto)).cuda_usable);
  EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kCuda), work(100)).backend, Backend::kCpu);
  EXPECT_EQ(lsfm::choose_backend(policy(BackendMode::kAuto), work(100000000ULL)).backend, Backend::kCpu);
}

TEST(ChooseBackend, ByDefaultAutoUsesTheGpuFrom320x240) {
  const auto below = lsfm::choose_backend(policy(BackendMode::kAuto), work(320ULL * 240ULL - 1), device());
  EXPECT_EQ(below.backend, Backend::kCpu);
  const auto at = lsfm::choose_backend(policy(BackendMode::kAuto), work(320ULL * 240ULL), device());
  EXPECT_EQ(at.backend, Backend::kCuda);
}

}  // namespace
