//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file performance_task.hpp
/// @brief Performance measurement task interface and implementations.

#pragma once

#include <eval/cv_measure.hpp>
#include <eval/measure_task.hpp>
#include <utility/format.hpp>
#include <utility/string_table.hpp>

#include <algorithm>

namespace lsfm {

// For backward compatibility, PerformanceMeasure is CVPerformanceMeasure
// since all existing code uses CV-specific features (width/height)
// Note: Include cv_measure.hpp to get PerformanceMeasure, CVPerformanceMeasure,
// and the pure PerformanceMeasureBase (if needed without CV dependency)

/// @brief Accumulate multiple performance measures into one (backward compatibility)
///
/// Same as accumulateCVMeasures().
/// @param measures Measures to combine
/// @param source_name Source name of the result
/// @param task_name Task name of the result
/// @return Measure with all durations and the average width and height
inline CVPerformanceMeasure accumulateMeasures(const CVPerformanceMeasureVector& measures,
                                               const std::string& source_name = std::string(),
                                               const std::string& task_name = std::string()) {
  return accumulateCVMeasures(measures, source_name, task_name);
}

/// @brief Performance task that measures execution time
///
/// @tparam InputDataT Type of the input data
template <typename InputDataT>
class PerformanceTask : public MeasureTask<InputDataT, CVPerformanceMeasure> {
 public:
  /// @brief Measure task base class
  using Base = MeasureTask<InputDataT, CVPerformanceMeasure>;
  /// @brief Type of the input data
  using InputData = InputDataT;
  /// @brief Type of the collected measures
  using Measures = CVPerformanceMeasure;

  /// @brief Construct a performance task.
  ///
  /// @param pt_name Name of the task
  /// @param pt_verbose Enable verbose output
  PerformanceTask(const std::string& pt_name, bool pt_verbose = false) : Base(pt_name, pt_verbose) {}
  ~PerformanceTask() override = default;

  using Base::measures;
  using Base::name;
  using Base::prepare;
  using Base::run;
  using Base::saveVisualResults;

  /// @brief Receive accumulated performance measure of all runs of this task
  ///
  /// @param source_name Source name given to the result
  /// @return Measure with the durations of all sources and their average width and height, named after this task
  CVPerformanceMeasure accumulatedMeasure(const std::string& source_name = std::string()) const {
    CVPerformanceMeasureVector all_measures;
    for (const auto& [key, measure] : this->measures_) {
      all_measures.push_back(measure);
    }
    return accumulateMeasures(all_measures, source_name, this->name);
  }
};

/// @brief Full performance test runner.
/// Runs performance tasks over data providers, collects timing results, and
/// formats them as a result table.
/// @tparam PerformanceTaskT The performance task type
template <typename PerformanceTaskT>
class PerformanceTest : public MeasureTaskRunner<PerformanceTaskT> {
 public:
  /// @brief Type of the tasks run
  using PerformanceTaskType = PerformanceTaskT;
  /// @brief Input data type of the tasks
  using InputData = typename PerformanceTaskType::InputData;
  /// @brief Measure task runner base class
  using Base = MeasureTaskRunner<PerformanceTaskType>;
  /// @brief Data provider type for the input
  using DataProviderType = DataProvider<InputData>;
  /// @brief List of data providers
  using DataProviderPtrList = typename Base::DataProviderPtrList;

  /// @brief Construct a performance test.
  ///
  /// @param pt_data_provider List of data providers
  /// @param pt_name Name of the test, used as the header of the label column
  /// @param pt_target_path Output path for visual results; stored in target_path, run() does not use it
  /// @param pt_verbose Enable verbose output
  /// @param pt_visual_results Enable saving visual results
  PerformanceTest(DataProviderPtrList pt_data_provider,
                  const std::string& pt_name,
                  const std::string& pt_target_path = std::string(),
                  bool pt_verbose = false,
                  bool pt_visual_results = false)
      : Base(std::move(pt_data_provider), pt_name, pt_target_path, pt_verbose, pt_visual_results) {}
  ~PerformanceTest() override = default;

  using Base::data_provider;
  using Base::input_tasks;
  using Base::name;
  using Base::run;

  bool show_total{false};       ///< @brief Show total time in result table
  bool show_mean{true};         ///< @brief Show mean time in result table
  bool show_std_dev{true};      ///< @brief Show standard deviation in result table
  bool show_mega_pixel{false};  ///< @brief Show mega-pixel count alongside source name

  /// @brief Generate result table from collected measures
  ///
  /// The table has one column per task and, per source and for the total, one row for each of show_total, show_mean
  /// and show_std_dev that is set. The sources are those of the first task. Times are in milliseconds.
  /// @return The table, empty if there is no task
  StringTable resultTable(bool /*fullReport*/ = false) override {
    if (this->input_tasks.empty()) return StringTable();

    // Collect all source names from first task
    std::vector<std::string> sources;
    for (const auto& [source_name, measure] : this->input_tasks.front()->measures()) {
      sources.push_back(source_name);
    }

    // Calculate rows per source (based on show* flags)
    std::size_t rows_per_source = 0;
    if (show_total) ++rows_per_source;
    if (show_mean) ++rows_per_source;
    if (show_std_dev) ++rows_per_source;
    if (rows_per_source == 0) rows_per_source = 1;  // At least one row

    // +1 for accumulated totals
    std::size_t total_rows = (sources.size() + 1) * rows_per_source + 1;  // +1 for header
    std::size_t total_cols = this->input_tasks.size() + 1;                // +1 for row labels

    StringTable table(total_rows, total_cols);

    // Header row
    table(0, 0) = this->name.empty() ? "Source" : this->name;
    for (std::size_t t = 0; t < this->input_tasks.size(); ++t) {
      table(0, t + 1) = this->input_tasks[t]->name;
    }

    // Data rows per source
    std::size_t row = 1;
    for (const auto& source : sources) {
      writeMeasureRow(source, table, row, rows_per_source);
      row += rows_per_source;
    }

    // Accumulated totals
    writeTotalRow(table, row, rows_per_source);

    return table;
  }

 protected:
  /// @brief Write measure rows for a single source into the result table.
  /// @param source Source name
  /// @param table Output string table
  /// @param row Starting row index
  /// @param rows_per_source Number of rows per source (total/mean/stddev)
  void writeMeasureRow(const std::string& source, StringTable& table, std::size_t row, std::size_t rows_per_source) {
    for (std::size_t t = 0; t < this->input_tasks.size(); ++t) {
      const auto& measures_map = this->input_tasks[t]->measures();
      auto it = measures_map.find(source);
      if (it == measures_map.end()) continue;

      const CVPerformanceMeasure& pm = it->second;
      writeMeasure(pm, table, t + 1, row, rows_per_source);
    }

    // Row labels
    std::string label = source;
    if (show_mega_pixel && !this->input_tasks.empty()) {
      const auto& measures_map = this->input_tasks.front()->measures();
      auto it = measures_map.find(source);
      if (it != measures_map.end()) {
        double mpix = it->second.megaPixels();
        label += utility::format(" (%.2f MP)", mpix);
      }
    }
    std::size_t r = row;
    if (show_total) table(r++, 0) = "total:" + label;
    if (show_mean) table(r++, 0) = "mean:" + label;
    if (show_std_dev) table(r, 0) = "sdev:" + label;
  }

  /// @brief Write accumulated total row into the result table.
  /// @param table Output string table
  /// @param row Starting row index
  /// @param rows_per_source Number of rows per source
  void writeTotalRow(StringTable& table, std::size_t row, std::size_t rows_per_source) {
    for (std::size_t t = 0; t < this->input_tasks.size(); ++t) {
      CVPerformanceMeasure acc = this->input_tasks[t]->accumulatedMeasure("Total");
      writeMeasure(acc, table, t + 1, row, rows_per_source);
    }
    std::size_t r = row;
    if (show_total) table(r++, 0) = "total:TOTAL";
    if (show_mean) table(r++, 0) = "mean:TOTAL";
    if (show_std_dev) table(r, 0) = "sdev:TOTAL";
  }

  /// @brief Write a single measure's values into the table.
  /// @param pm Performance measure to write
  /// @param table Output string table
  /// @param col Column index for this task
  /// @param row Starting row index
  ///
  /// The last, unnamed parameter is the number of rows per source, which
  /// this writer does not use.
  void writeMeasure(const CVPerformanceMeasure& pm,
                    StringTable& table,
                    std::size_t col,
                    std::size_t row,
                    std::size_t /*rows_per_source*/) {
    PerformanceResult res = pm.computeResult();
    std::size_t r = row;
    if (show_total) table(r++, col) = utility::format("%.3f", res.total);
    if (show_mean) table(r++, col) = utility::format("%.3f", res.mean);
    if (show_std_dev) table(r, col) = utility::format("%.3f", res.stddev);
  }
};

// Note: PerformanceTestPtr alias is defined in cv_performance_task.hpp for legacy compatibility

}  // namespace lsfm
