/// @file test_environment.cpp
/// @brief Tests of the backend policy read from environment variables

#include <gpu/backend.hpp>
#include <gpu/environment.hpp>

#include <gtest/gtest.h>

#include <map>
#include <stdexcept>
#include <string>

namespace {

using lsfm::BackendMode;
using lsfm::BackendPolicy;

lsfm::EnvironmentLookup lookup(const std::map<std::string, std::string>& variables) {
  return [variables](const std::string& name) -> std::optional<std::string> {
    const auto found = variables.find(name);
    if (found == variables.end()) return std::nullopt;
    return found->second;
  };
}

TEST(BackendPolicyFromEnvironment, VariablesSetTheFields) {
  const auto policy = BackendPolicy::from_environment(
      lookup({{"LSFM_BACKEND", "cpu"}, {"LSFM_MIN_PIXELS", "500000"}, {"LSFM_CUDA_DEVICE", "1"}}));
  EXPECT_EQ(policy.mode, BackendMode::kCpu);
  EXPECT_EQ(policy.min_pixels, 500000U);
  EXPECT_EQ(policy.device, 1);
}

TEST(BackendPolicyFromEnvironment, UnsetVariablesLeaveTheDefaults) {
  const auto policy = BackendPolicy::from_environment(lookup({}));
  EXPECT_EQ(policy.mode, BackendMode::kAuto);
  EXPECT_EQ(policy.min_pixels, lsfm::kDefaultMinPixels);
  EXPECT_EQ(policy.device, 0);
}

TEST(BackendPolicyFromEnvironment, OneVariableLeavesTheOthersAtTheirDefaults) {
  const auto policy = BackendPolicy::from_environment(lookup({{"LSFM_MIN_PIXELS", "0"}}));
  EXPECT_EQ(policy.mode, BackendMode::kAuto);
  EXPECT_EQ(policy.min_pixels, 0U);
}

TEST(BackendPolicyFromEnvironment, ModeIgnoresCase) {
  EXPECT_EQ(BackendPolicy::from_environment(lookup({{"LSFM_BACKEND", "CUDA"}})).mode, BackendMode::kCuda);
  EXPECT_EQ(BackendPolicy::from_environment(lookup({{"LSFM_BACKEND", "Auto"}})).mode, BackendMode::kAuto);
}

TEST(BackendPolicyFromEnvironment, MalformedValueNamesTheVariableAndTheValue) {
  const std::map<std::string, std::string> bad[] = {
      {{"LSFM_BACKEND", "cuada"}},   {{"LSFM_BACKEND", ""}},
      {{"LSFM_MIN_PIXELS", "-3"}},   {{"LSFM_MIN_PIXELS", "12k"}},
      {{"LSFM_MIN_PIXELS", ""}},     {{"LSFM_CUDA_DEVICE", "-1"}},
      {{"LSFM_CUDA_DEVICE", "one"}}, {{"LSFM_MIN_PIXELS", "99999999999999999999999"}}};
  for (const auto& variables : bad) {
    const auto& [name, value] = *variables.begin();
    try {
      (void)BackendPolicy::from_environment(lookup(variables));
      ADD_FAILURE() << name << "=" << value << " did not throw";
    } catch (const std::invalid_argument& error) {
      const std::string message = error.what();
      EXPECT_NE(message.find(name), std::string::npos) << message;
      EXPECT_NE(message.find("'" + value + "'"), std::string::npos) << message;
    }
  }
}

TEST(BackendMode, NamesRoundTrip) {
  for (const auto mode : {BackendMode::kAuto, BackendMode::kCpu, BackendMode::kCuda}) {
    EXPECT_EQ(lsfm::parse_backend_mode(lsfm::to_string(mode)), mode);
  }
  EXPECT_THROW((void)lsfm::parse_backend_mode("gpu"), std::invalid_argument);
}

}  // namespace
