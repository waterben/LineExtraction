//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file performance_measure.hpp
/// @brief Generic performance measurement structures and timing strategies.

#pragma once

#include <eval/measure.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

namespace lsfm {

/// @brief Performance results in milliseconds.
struct PerformanceResult {
  double total{};   ///< @brief Total time across all iterations
  double mean{};    ///< @brief Mean time per iteration
  double stddev{};  ///< @brief Standard deviation of iteration times
};

/// @brief Timing strategy interface for dependency injection.
///
/// Abstracts the timing mechanism, allowing different backends:
/// - std::chrono (default, portable)
/// - OpenCV cv::getTickCount() (for CV applications)
/// - Custom high-resolution timers
struct TimingStrategy {
  virtual ~TimingStrategy() = default;

  /// @brief Get current timestamp in ticks of this strategy
  ///
  /// @return Timestamp; the length of a tick depends on the strategy
  virtual std::uint64_t now() const = 0;

  /// @brief Convert ticks to milliseconds
  ///
  /// @param ticks Duration in ticks of this strategy
  /// @return Duration in milliseconds
  virtual double to_milliseconds(std::uint64_t ticks) const = 0;
};

/// @brief Standard chrono-based timing strategy.
/// Uses std::chrono::high_resolution_clock for portable nanosecond resolution.
struct ChronoTimingStrategy : public TimingStrategy {
  /// @brief Get current timestamp in nanoseconds.
  /// @return Nanoseconds since the epoch of std::chrono::high_resolution_clock
  std::uint64_t now() const override {
    return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                          std::chrono::high_resolution_clock::now().time_since_epoch())
                                          .count());
  }

  /// @brief Convert nanosecond ticks to milliseconds.
  /// @param ticks Duration in nanoseconds
  /// @return Duration in milliseconds
  double to_milliseconds(std::uint64_t ticks) const override {
    return static_cast<double>(ticks) / 1'000'000.0;  // ns to ms
  }
};

/// @brief Generic performance measure (no CV-specific fields)
///
/// Design principles:
/// - Contains only timing-related data
/// - Domain-specific data (width/height) goes into derived classes or metadata
/// - Supports pluggable timing strategies
///
/// @note For backward compatibility, use PerformanceMeasure (alias to CVPerformanceMeasure)
///       when CV-specific features (width/height) are needed.
struct PerformanceMeasureBase : public Measure {
  /// @brief Type of the computed result
  using Result = PerformanceResult;

  /// @brief Default constructor
  PerformanceMeasureBase() = default;

  /// @brief Constructor with names only (for accumulation)
  ///
  /// @param sn Source name
  /// @param tn Task name
  PerformanceMeasureBase(const std::string& sn, const std::string& tn) {
    source_name = sn;
    task_name = tn;
  }

  /// @brief Measurements in ticks (strategy-specific units)
  /// @note Legacy code uses 'measures' - now renamed to 'durations' for clarity
  std::vector<std::uint64_t> durations{};

  /// @brief Compute result using given timing strategy
  ///
  /// @param strategy Converts the stored ticks to milliseconds
  /// @return Total, mean and standard deviation of the stored durations in milliseconds
  PerformanceResult computeResult(const TimingStrategy& strategy) const { return computeResult(durations, strategy); }

  /// @brief Compute result from duration vector using given strategy
  ///
  /// The standard deviation is the one of the population (division by the number of durations).
  /// @param data Durations in ticks of @p strategy
  /// @param strategy Converts the ticks to milliseconds
  /// @return Total, mean and standard deviation in milliseconds, all zero if @p data is empty
  static PerformanceResult computeResult(const std::vector<std::uint64_t>& data, const TimingStrategy& strategy) {
    PerformanceResult ret{};
    if (data.empty()) return ret;

    double sqr_sum = 0;
    for (auto duration : data) {
      double ms = strategy.to_milliseconds(duration);
      ret.total += ms;
      sqr_sum += ms * ms;
    }
    ret.mean = ret.total / static_cast<double>(data.size());
    ret.stddev = std::sqrt(std::abs(sqr_sum / static_cast<double>(data.size()) - ret.mean * ret.mean));
    return ret;
  }

  void clear() override {
    Measure::clear();
    durations.clear();
  }

  /// @brief Append a single duration
  ///
  /// @param duration Duration in timing strategy ticks
  void append(std::uint64_t duration) { durations.push_back(duration); }

  /// @brief Append durations from another measure
  ///
  /// @param other Measure whose durations are appended; its names and metadata are ignored
  void append(const PerformanceMeasureBase& other) {
    durations.insert(durations.end(), other.durations.begin(), other.durations.end());
  }
};

/// @brief List of generic performance measures.
using PerformanceMeasureBaseVector = std::vector<PerformanceMeasureBase>;

/// @brief Accumulate multiple performance measures into one
///
/// The durations of all measures are concatenated; their names and metadata are not copied.
/// @param measures Measures to combine
/// @param source_name Source name of the result
/// @param task_name Task name of the result
/// @return The combined measure
inline PerformanceMeasureBase accumulateBaseMeasures(const PerformanceMeasureBaseVector& measures,
                                                     const std::string& source_name = std::string(),
                                                     const std::string& task_name = std::string()) {
  PerformanceMeasureBase ret{source_name, task_name};
  if (measures.empty()) return ret;

  for (const auto& pm : measures) {
    ret.durations.insert(ret.durations.end(), pm.durations.begin(), pm.durations.end());
  }
  return ret;
}

/// @brief Default timing strategy (chrono-based)
///
/// @return Reference to a function-local static that lives until program exit
inline const ChronoTimingStrategy& defaultTimingStrategy() {
  static ChronoTimingStrategy strategy;
  return strategy;
}

}  // namespace lsfm
