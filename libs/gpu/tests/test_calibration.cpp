/// @file test_calibration.cpp
/// @brief Tests of the calibration: the crossover of its samples, its file and the one applied by default

#include <gpu/calibration.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using lsfm::CalibrationSample;

TEST(Crossover, IsTheStartOfTheLastGpuWin) {
  // The GPU wins at 1 000 000 px, loses at 2 073 600 px and wins from 8 294 400 px up.
  const std::vector<CalibrationSample> samples = {
      {150000, 0.1, 0.4}, {1000000, 1.0, 0.9}, {2073600, 1.5, 2.0}, {8294400, 9.0, 4.0}};
  EXPECT_EQ(lsfm::find_crossover(samples), 8294400U);
}

TEST(Crossover, DoesNotDependOnTheOrderOfTheSamples) {
  const std::vector<CalibrationSample> samples = {
      {8294400, 9.0, 4.0}, {150000, 0.1, 0.4}, {2073600, 1.5, 2.0}, {1000000, 1.0, 0.9}};
  EXPECT_EQ(lsfm::find_crossover(samples), 8294400U);
}

TEST(Crossover, IsTheSmallestSizeWhenTheGpuAlwaysWins) {
  const std::vector<CalibrationSample> samples = {{150000, 0.4, 0.1}, {1000000, 2.0, 0.5}};
  EXPECT_EQ(lsfm::find_crossover(samples), 150000U);
}

TEST(Crossover, IsNeverWhenTheGpuLosesAtTheLargestSize) {
  const std::vector<CalibrationSample> samples = {{150000, 0.4, 0.1}, {8294400, 8.0, 9.0}};
  EXPECT_EQ(lsfm::find_crossover(samples), lsfm::kNeverPixels);
}

TEST(Crossover, NeedsTheMarginOfFivePercent) {
  EXPECT_EQ(lsfm::find_crossover({{1000, 1.0, 0.96}}), lsfm::kNeverPixels);
  EXPECT_EQ(lsfm::find_crossover({{1000, 1.0, 0.95}}), 1000U);
}

TEST(Crossover, RejectsSamplesThatCannotBeTimes) {
  EXPECT_THROW((void)lsfm::find_crossover({}), std::invalid_argument);
  EXPECT_THROW((void)lsfm::find_crossover({{1000, 0.0, 1.0}}), std::invalid_argument);
  EXPECT_THROW((void)lsfm::find_crossover({{1000, 1.0, -1.0}}), std::invalid_argument);
  EXPECT_THROW((void)lsfm::find_crossover({{1000, 1.0, 0.5}, {1000, 1.0, 2.0}}), std::invalid_argument);
}

lsfm::CudaDevice test_device() {
  lsfm::CudaDevice device;
  device.name = "Test GPU";
  device.major = 8;
  device.minor = 6;
  device.total_memory = 6ULL << 30;
  device.compatible = true;
  return device;
}

lsfm::Calibration two_operations() {
  lsfm::Calibration calibration(test_device());
  calibration.set_samples("gradient.sobel.3",
                          {{150000, 0.1234567890123, 0.4}, {1000000, 1.0, 0.9}, {8294400, 9.0, 4.0}});
  calibration.set_samples("gradient.gauss.5", {{150000, 0.3, 0.5}, {8294400, 8.0, 9.0}});
  return calibration;
}

/// @brief A file name in a directory of its own that is removed at the end of the test
class CalibrationFile : public ::testing::Test {
 protected:
  void SetUp() override {
    const auto* info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = std::filesystem::path(::testing::TempDir()) / (std::string("lsfm_gpu_") + info->name());
    std::filesystem::remove_all(dir_);
    std::filesystem::create_directories(dir_);
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }
  [[nodiscard]] std::string path(const std::string& name) const { return (dir_ / name).string(); }
  void write(const std::string& name, const std::string& text) const { std::ofstream(path(name)) << text; }

 private:
  std::filesystem::path dir_{};
};

TEST_F(CalibrationFile, SurvivesARoundTripIncludingNever) {
  const lsfm::Calibration written = two_operations();
  ASSERT_EQ(written.min_pixels("gradient.gauss.5"), lsfm::kNeverPixels);
  written.save(path("calibration.json"));
  const lsfm::Calibration read = lsfm::Calibration::load(path("calibration.json"));
  EXPECT_TRUE(read == written);
  EXPECT_EQ(read.min_pixels("gradient.gauss.5"), lsfm::kNeverPixels);
  EXPECT_EQ(read.min_pixels("gradient.sobel.3"), 1000000U);
  EXPECT_EQ(read.device().name, "Test GPU");
  EXPECT_EQ(read.entries().at("gradient.sobel.3").samples.front().cpu_ms, 0.1234567890123);
}

TEST_F(CalibrationFile, SaveCreatesTheDirectoryOfThePath) {
  two_operations().save(path("nested/deeper/calibration.json"));
  EXPECT_TRUE(std::filesystem::exists(path("nested/deeper/calibration.json")));
}

TEST_F(CalibrationFile, ACorruptFileIsAnErrorNamingIt) {
  write("corrupt.json", "this is not a calibration");
  try {
    (void)lsfm::Calibration::load(path("corrupt.json"));
    FAIL() << "load did not throw";
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string(error.what()).find("corrupt.json"), std::string::npos) << error.what();
  }
}

TEST_F(CalibrationFile, AMissingFileIsAnErrorNamingIt) {
  try {
    (void)lsfm::Calibration::load(path("missing.json"));
    FAIL() << "load did not throw";
  } catch (const std::runtime_error& error) {
    EXPECT_NE(std::string(error.what()).find("missing.json"), std::string::npos) << error.what();
  }
}

TEST_F(CalibrationFile, AnotherFormatVersionOrAMissingFieldIsAnError) {
  write("version.json", R"({"format_version": 2, "device": {"name": "x", "major": 1, "minor": 0}, "operations": {}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("version.json")), std::runtime_error);
  write("nodevice.json", R"({"format_version": 1, "operations": {}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("nodevice.json")), std::runtime_error);
  write("badsample.json",
        R"({"format_version": 1, "device": {"name": "x", "major": 1, "minor": 0},
            "operations": {"op": {"min_pixels": 5, "samples": [{"pixels": 5, "cpu_ms": "slow", "gpu_ms": 1}]}}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("badsample.json")), std::runtime_error);
  write("negative.json",
        R"({"format_version": 1, "device": {"name": "x", "major": 1, "minor": 0},
            "operations": {"op": {"min_pixels": 5, "samples": [{"pixels": -5, "cpu_ms": 1, "gpu_ms": 1}]}}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("negative.json")), std::runtime_error);
  write("hugemajor.json",
        R"({"format_version": 1, "device": {"name": "x", "major": 99999999999, "minor": 0}, "operations": {}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("hugemajor.json")), std::runtime_error);
  // The largest unsigned number would be -1 if it were read as a signed one.
  write(
      "wrapmajor.json",
      R"({"format_version": 1, "device": {"name": "x", "major": 18446744073709551615, "minor": 0}, "operations": {}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("wrapmajor.json")), std::runtime_error);
  // A stored crossover that the samples do not give, and a sample set that is empty or repeats a size.
  const std::string header = R"({"format_version": 1, "device": {"name": "x", "major": 1, "minor": 0}, "operations": )";
  write("disagree.json",
        header + R"({"op": {"min_pixels": 0, "samples": [{"pixels": 5, "cpu_ms": 1, "gpu_ms": 2}]}}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("disagree.json")), std::runtime_error);
  write("empty.json", header + R"({"op": {"min_pixels": "never", "samples": []}}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("empty.json")), std::runtime_error);
  write("twice.json", header + R"({"op": {"min_pixels": 5, "samples": [{"pixels": 5, "cpu_ms": 2, "gpu_ms": 1},
                                                          {"pixels": 5, "cpu_ms": 2, "gpu_ms": 1}]}}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("twice.json")), std::runtime_error);
  write("zerotime.json",
        R"({"format_version": 1, "device": {"name": "x", "major": 1, "minor": 0},
            "operations": {"op": {"min_pixels": 5, "samples": [{"pixels": 5, "cpu_ms": 0, "gpu_ms": 1}]}}})");
  EXPECT_THROW((void)lsfm::Calibration::load(path("zerotime.json")), std::runtime_error);
}

lsfm::EnvironmentLookup lookup(const std::map<std::string, std::string>& variables) {
  return [variables](const std::string& name) -> std::optional<std::string> {
    const auto found = variables.find(name);
    if (found == variables.end()) return std::nullopt;
    return found->second;
  };
}

TEST(CalibrationPath, TheVariableComesFirst) {
  const auto path = lsfm::default_calibration_path(
      lookup({{"LSFM_CALIBRATION", "/data/cal.json"}, {"XDG_CONFIG_HOME", "/xdg"}, {"HOME", "/home/u"}}));
  EXPECT_EQ(path, "/data/cal.json");
}

TEST(CalibrationPath, ThePerUserFileFollowsTheXdgConfigHomeThenHome) {
  EXPECT_EQ(lsfm::default_calibration_path(lookup({{"XDG_CONFIG_HOME", "/xdg"}, {"HOME", "/home/u"}})),
            (std::filesystem::path("/xdg") / "lsfm" / "calibration.json").string());
  EXPECT_EQ(lsfm::default_calibration_path(lookup({{"HOME", "/home/u"}})),
            (std::filesystem::path("/home/u") / ".config" / "lsfm" / "calibration.json").string());
  EXPECT_EQ(lsfm::default_calibration_path(lookup({{"APPDATA", "C:/Users/u/AppData/Roaming"}})),
            (std::filesystem::path("C:/Users/u/AppData/Roaming") / "lsfm" / "calibration.json").string());
  EXPECT_TRUE(lsfm::default_calibration_path(lookup({})).empty());
}

class ActiveCalibration : public CalibrationFile {
 protected:
  std::ostringstream log_{};
  lsfm::OnceWarner warner_{log_};
};

TEST_F(ActiveCalibration, IsAppliedOnTheDeviceItWasMeasuredOn) {
  two_operations().save(path("cal.json"));
  const auto loaded =
      lsfm::load_active_calibration(lookup({{"LSFM_CALIBRATION", path("cal.json")}}), test_device(), &warner_);
  ASSERT_TRUE(loaded.has_value());
  const lsfm::Calibration active = loaded.value_or(lsfm::Calibration());
  EXPECT_EQ(active.min_pixels("gradient.sobel.3"), 1000000U);
  EXPECT_TRUE(log_.str().empty());
}

TEST_F(ActiveCalibration, IsIgnoredWithAWarningOnAnotherDevice) {
  two_operations().save(path("cal.json"));
  lsfm::CudaDevice other = test_device();
  other.name = "Other GPU";
  const auto variables = lookup({{"LSFM_CALIBRATION", path("cal.json")}});
  EXPECT_FALSE(lsfm::load_active_calibration(variables, other, &warner_).has_value());
  EXPECT_FALSE(lsfm::load_active_calibration(variables, other, &warner_).has_value());
  const std::string text = log_.str();
  EXPECT_NE(text.find("Test GPU"), std::string::npos) << text;
  EXPECT_NE(text.find("Other GPU"), std::string::npos) << text;
  EXPECT_EQ(std::count(text.begin(), text.end(), '\n'), 1) << text;
}

TEST_F(ActiveCalibration, IsIgnoredOnAMachineWithoutADevice) {
  two_operations().save(path("cal.json"));
  EXPECT_FALSE(lsfm::load_active_calibration(lookup({{"LSFM_CALIBRATION", path("cal.json")}}), std::nullopt, &warner_)
                   .has_value());
  EXPECT_TRUE(log_.str().empty());
}

TEST_F(ActiveCalibration, ANamedFileThatIsMissingOrCorruptIsAnError) {
  EXPECT_THROW((void)lsfm::load_active_calibration(lookup({{"LSFM_CALIBRATION", path("missing.json")}}), test_device(),
                                                   &warner_),
               std::runtime_error);
  write("corrupt.json", "{");
  EXPECT_THROW((void)lsfm::load_active_calibration(lookup({{"LSFM_CALIBRATION", path("corrupt.json")}}), test_device(),
                                                   &warner_),
               std::runtime_error);
}

TEST_F(ActiveCalibration, APerUserFileThatDoesNotExistIsNoCalibration) {
  EXPECT_FALSE(
      lsfm::load_active_calibration(lookup({{"XDG_CONFIG_HOME", path("none")}}), test_device(), &warner_).has_value());
  EXPECT_FALSE(lsfm::load_active_calibration(lookup({}), test_device(), &warner_).has_value());
}

TEST_F(ActiveCalibration, ThePerUserFileIsRead) {
  two_operations().save(path("xdg/lsfm/calibration.json"));
  const auto active =
      lsfm::load_active_calibration(lookup({{"XDG_CONFIG_HOME", path("xdg")}}), test_device(), &warner_);
  EXPECT_TRUE(active.has_value());
}

}  // namespace
