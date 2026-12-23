/// @file test_device_task.cpp
/// @brief Holds the task of the GPU benchmarks to its rule: a GPU row never shows a time the CPU was measured for

#include "evaluation/performance/support/device_task.hpp"
#include <gpu/backend.hpp>
#include <opencv2/core.hpp>

#include <gtest/gtest.h>

#include <cstddef>
#include <memory>
#include <vector>

namespace {

/// @brief An operator that says where it ran, by a script of one entry per call
struct ScriptedOp {
  std::vector<bool> on_device{};
  int* calls{nullptr};
  bool last{false};
};

class ScriptedTask : public lsfm::perf::DeviceTask<ScriptedOp> {
 public:
  using lsfm::perf::DeviceTask<ScriptedOp>::DeviceTask;

 protected:
  void compute(ScriptedOp& op, const cv::Mat& /*src*/) override {
    const auto call = static_cast<std::size_t>((*op.calls)++);
    op.last = call < op.on_device.size() && op.on_device[call];
  }

  lsfm::BackendChoice choice(const ScriptedOp& op) const override {
    if (op.last) return {lsfm::Backend::kCuda, "scripted"};
    return {lsfm::Backend::kCpu, "scripted to fail"};
  }
};

/// @brief The number of times a task holds after one image of three loops, and how often its operator ran
struct Outcome {
  std::size_t times{0};
  int calls{0};
};

Outcome run(const std::vector<bool>& on_device, bool needs_cuda) {
  Outcome outcome;
  const auto make = [&] { return std::make_unique<ScriptedOp>(ScriptedOp{on_device, &outcome.calls}); };
  ScriptedTask task("scripted", make, needs_cuda);
  task.prepare(lsfm::CVPerformanceData("image", cv::Mat(8, 8, CV_8UC1, cv::Scalar(0))));
  lsfm::CVPerformanceTaskBase& base = task;
  base.run(3);
  base.measure();
  for (const auto& [name, measure] : task.measures()) outcome.times += measure.durations.size();
  return outcome;
}

TEST(DeviceTask, AGpuRowKeepsTheTimesOfTheDevice) {
  const Outcome outcome = run(std::vector<bool>(20, true), true);
  EXPECT_EQ(outcome.times, 3U);
  EXPECT_GE(outcome.calls, 4);  // one more that shows whether the device takes the image
}

TEST(DeviceTask, AnImageTheDeviceRefusesIsNotTimed) {
  const Outcome outcome = run({}, true);
  EXPECT_EQ(outcome.times, 0U);
  EXPECT_EQ(outcome.calls, 1);  // the CPU does not run the loops for nothing
}

TEST(DeviceTask, ADeviceThatFailsInOneLoopLeavesNoTime) {
  const int calls = run(std::vector<bool>(20, true), true).calls;
  for (int failing = 1; failing < calls; ++failing) {
    std::vector<bool> script(20, true);
    script[static_cast<std::size_t>(failing)] = false;
    EXPECT_EQ(run(script, true).times, 0U) << "call " << failing;
  }
}

TEST(DeviceTask, ACpuRowIsTimedWhereverItRan) { EXPECT_EQ(run({}, false).times, 3U); }

}  // namespace
