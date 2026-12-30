//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file task.hpp
/// @brief Base task and task runner interfaces for evaluation framework.
/// Provides abstract base classes for implementing evaluation tasks that can be run in loops.

#pragma once

#include <utility/string_table.hpp>

#include <any>
#include <memory>
#include <string>

namespace lsfm {

/// @brief Generic input data struct for evaluation tasks.
/// Base class for all input data types containing common fields.
/// Extend this for domain-specific input data.
struct GenericInputData {
  GenericInputData() = default;
  /// @brief Construct with a name.
  /// @param n Name of the input data source
  explicit GenericInputData(const std::string& n) : name(n) {}
  virtual ~GenericInputData() = default;

  std::string name{};  ///< @brief Name of data source
};

/// @brief Type-erased task interface for Python binding
///
/// This interface provides a stable ABI that can be easily wrapped
/// with pybind11. All methods use simple types (strings, size_t)
/// instead of templates.
///
/// Usage with pybind11:
/// @code
/// py::class_<ITask, std::shared_ptr<ITask>>(m, "ITask")
///     .def("prepare", &ITask::prepareAny)
///     .def("run", &ITask::run)
///     .def("name", &ITask::taskName);
/// @endcode
struct ITask {
  virtual ~ITask() = default;

  /// @brief Get task name
  ///
  /// @return Name of the task
  virtual const std::string& taskName() const = 0;

  /// @brief Prepare task with type-erased input
  /// @param data Input data wrapped in std::any
  virtual void prepareAny(const std::any& data) = 0;

  /// @brief Run the task
  /// @param loops Number of iterations
  virtual void run(std::size_t loops) = 0;

  /// @brief Check if task is verbose
  ///
  /// @return True if the task produces verbose output
  virtual bool isVerbose() const = 0;

  /// @brief Reset task state
  virtual void reset() = 0;

  /// @brief Save visual results
  ///
  /// @param target_path Output location; what is written there is up to the implementation
  virtual void saveVisualResults(const std::string& target_path) = 0;
};

/// @brief Shared pointer to a type-erased task.
using ITaskPtr = std::shared_ptr<ITask>;
/// @brief List of type-erased tasks.
using ITaskPtrList = std::vector<ITaskPtr>;

/// @brief Base task class with prepare() support
///
/// Design principles:
/// - Implements ITask for Python binding compatibility
/// - Provides prepare() method as per thesis architecture
/// - Uses template method pattern for run loop
struct Task : public ITask {
  /// @brief Construct a task.
  ///
  /// @param task_name Name of the task
  /// @param task_verbose Enable verbose output
  Task(const std::string& task_name, bool task_verbose = false) : name(task_name), verbose(task_verbose) {}
  ~Task() override = default;

  /// @brief Shared pointer to a task
  using Ptr = std::shared_ptr<Task>;
  /// @brief List of shared task pointers
  using PtrList = std::vector<Ptr>;

  // ITask interface implementation
  const std::string& taskName() const override { return name; }
  bool isVerbose() const override { return verbose; }
  void reset() override {}
  void saveVisualResults(const std::string& /*target_path*/) override {}

  /// @brief Prepare task with type-erased input (for Python)
  ///
  /// Calls prepare() if @p data holds exactly a GenericInputData, not a type derived from it.
  /// @param data Input data wrapped in std::any
  void prepareAny(const std::any& data) override {
    // Input of another type is left alone; subclasses may override to handle their specific types.
    if (const auto* input = std::any_cast<GenericInputData>(&data)) prepare(*input);
  }

  /// @brief Prepare task with generic input data
  /// @param data Input data to prepare for processing
  virtual void prepare(const GenericInputData& data) { static_cast<void>(data); }

  /// @brief Run eval task and collect data in measures
  ///
  /// @param loops Number of iterations
  void run(std::size_t loops) override = 0;

  /// @brief Name of task
  std::string name{};
  /// @brief Verbose output
  bool verbose{};
};

/// @brief Task runner that executes a collection of tasks
class TaskRunner {
 public:
  /// @brief Construct a task runner.
  ///
  /// @param tr_name Name of the runner
  /// @param tr_verbose Enable verbose output
  /// @param tr_visual_results Enable visual output
  TaskRunner(const std::string& tr_name, bool tr_verbose = false, bool tr_visual_results = false)
      : name(tr_name), verbose{tr_verbose}, visual_results{tr_visual_results} {}
  virtual ~TaskRunner() = default;

  /// @brief Name of task runner
  std::string name{};
  /// @brief Enable verbose output
  bool verbose{};
  /// @brief Enable visual output
  bool visual_results{};

  /// @brief Run tasks
  ///
  /// @param loops Number of iterations each task run is given
  virtual void run(std::size_t loops) = 0;

  /// @brief Collect result data from tasks
  virtual void collect(const Task& /*task*/) {}

  /// @brief Clears internal results
  virtual void clear() {}

  /// @brief Get results
  ///
  /// @param fullReport Request for a more detailed table; the base class ignores it
  /// @return Table of results, empty in the base class
  virtual StringTable resultTable(bool fullReport = false) {
    static_cast<void>(fullReport);
    return StringTable();
  }

  /// @brief List of tasks to run
  typename Task::PtrList tasks{};
};

}  // namespace lsfm
