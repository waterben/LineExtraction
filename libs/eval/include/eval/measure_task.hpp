//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file measure_task.hpp
/// @brief Task interface for measurement collection.
/// Provides base interface for tasks that collect measurements.

#pragma once

#include <eval/input_task.hpp>
#include <eval/measure.hpp>

#include <map>

namespace lsfm {

/// @brief Task that collects measurements during execution
///
/// @tparam InputDataT Type of input data (must inherit from GenericInputData)
/// @tparam MeasuresT Type of measure to collect (must inherit from Measure and declare a Result type)
template <typename InputDataT, typename MeasuresT>
class MeasureTask : public InputTask<InputDataT> {
 public:
  /// @brief Type of the input data
  using InputData = InputDataT;
  /// @brief Type of the collected measures
  using Measures = MeasuresT;
  /// @brief Result type of a measure
  using Result = typename Measures::Result;
  /// @brief Input task base class
  using Base = InputTask<InputDataT>;
  /// @brief Measures by source name
  using MeasuresMap = std::map<std::string, Measures>;

  /// @brief Construct a measure task.
  ///
  /// @param mt_name Name of the task
  /// @param mt_verbose Enable verbose output
  MeasureTask(const std::string& mt_name, bool mt_verbose = false) : Base(mt_name, mt_verbose) {}
  ~MeasureTask() override = default;

  using Base::prepare;
  using Base::run;
  using Base::saveVisualResults;

  using Task::name;
  using Task::verbose;

  void reset() override { measures_.clear(); }

  /// @brief Measure and record data after run (public for TaskRunner access)
  virtual void measure() = 0;

  /// @brief Access measures
  ///
  /// @return Measures recorded since the last reset(), by source name
  const MeasuresMap& measures() const { return measures_; }

 protected:
  /// @brief Task measures from run by source name
  MeasuresMap measures_{};
};

/// @brief Task runner that collects measurements from measure tasks.
/// Extends InputTaskRunner to call measure() after each task run and
/// accumulate results.
/// @tparam MeasureTaskT The measure task type
template <typename MeasureTaskT>
class MeasureTaskRunner : public InputTaskRunner<MeasureTaskT> {
 public:
  /// @brief Type of the tasks run
  using MeasureTaskType = MeasureTaskT;
  /// @brief Input data type of the tasks
  using InputData = typename MeasureTaskType::InputData;
  /// @brief Type of the collected measures
  using Measures = typename MeasureTaskType::Measures;
  /// @brief Result type of a measure
  using Result = typename MeasureTaskType::Result;
  /// @brief Input task runner base class
  using Base = InputTaskRunner<MeasureTaskType>;
  /// @brief List of data providers
  using DataProviderPtrList = typename Base::DataProviderPtrList;

  /// @brief Construct a measure task runner.
  /// @param tr_data_provider List of data providers
  /// @param tr_name Name of this task runner
  /// @param tr_target_path Output path for visual results; stored in target_path, run() does not use it
  /// @param tr_verbose Enable verbose output
  /// @param tr_visual_results Enable saving visual results
  MeasureTaskRunner(DataProviderPtrList tr_data_provider,
                    const std::string& tr_name,
                    const std::string& tr_target_path = std::string(),
                    bool tr_verbose = false,
                    bool tr_visual_results = false)
      : Base(std::move(tr_data_provider), tr_name, tr_target_path, tr_verbose, tr_visual_results), results_() {}
  ~MeasureTaskRunner() override = default;

  using Base::data_provider;
  using Base::input_tasks;
  using Base::name;
  using Base::run;
  using Base::target_path;
  using Base::verbose;
  using Base::visual_results;

  /// @brief Run tasks - overridden to call measure() after each task run
  ///
  /// The tasks are collected once, after all data has been processed. Results of an earlier run stay until
  /// clear() is called.
  /// @param loops Number of timed iterations per data item
  /// @throws std::runtime_error if a data provider pointer is null
  void run(std::size_t loops) override {
    std::cout << "Starting task sequence: " << this->name << std::endl;
    int64 start = cv::getTickCount();

    // Reset all tasks before starting
    for (auto& task : this->input_tasks) {
      task->reset();
    }

    for (auto& dp : this->data_provider) {
      if (!dp) {
        throw std::runtime_error("Empty/invalid data provider detected.");
      }
      // Rewind data provider to start
      dp->rewind();
      // Prepare input data for all tasks
      InputData data;
      while (dp->get(data)) {
        this->prepareInputData(data);
        for (auto& task : this->input_tasks) {
          // Prepare task by providing new data input
          task->prepare(data);
          // Run task the specified number of loops
          task->run(loops);
          // Record measurement after run
          task->measure();
        }
      }
    }

    // A task keeps the measures of all images, so they are collected once at the end
    for (auto& task : this->input_tasks) {
      this->collect(*task);
    }

    std::cout << "Task sequence " << this->name
              << " done: " << static_cast<double>((cv::getTickCount() - start)) / cv::getTickFrequency() << "s"
              << std::endl;
  }

  /// @brief Collect results from a completed task.
  /// @param task The task from which to collect measures
  void collect(const Task& task) override {
    const auto& mtask = static_cast<const MeasureTaskType&>(task);
    for (const auto& [source_name, measure] : mtask.measures()) {
      results_.push_back({source_name, mtask.name, measure});
    }
  }

  /// @brief Clear all accumulated results.
  void clear() override { results_.clear(); }

 protected:
  /// @brief Internal structure holding a single measurement result.
  struct DataProviderTaskMeasure {
    std::string provider{};  ///< @brief Data provider source name
    std::string task{};      ///< @brief Task name that produced the measure
    Measures measures{};     ///< @brief Collected measurement data
  };
  /// @brief Accumulated measurement results.
  std::vector<DataProviderTaskMeasure> results_;
};

}  // namespace lsfm
