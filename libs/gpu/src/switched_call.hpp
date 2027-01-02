//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file switched_call.hpp
/// @brief What the switched classes that work on pairs of lines hold, and how each runs a call.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/device_memory_pool.hpp>
#include <gpu/line_filter.hpp>

#include <cstddef>
#include <cstdint>
#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace lsfm {
namespace detail {

/// @brief The policy, the context and the last result of a class whose calls take two sets of lines and give pairs.
struct SwitchedCall {
  BackendPolicy policy;                        ///< @brief What the caller asks for
  BackendContext context;                      ///< @brief What the machine offers
  std::unique_ptr<DeviceMemoryPool> memory{};  ///< @brief The device memory that stays allocated between calls
  BackendChoice choice{};                      ///< @brief The choice of the last call
  LinePairs pairs{};                           ///< @brief Its result

  /// @brief Start without a result.
  /// @param p What the caller asks for.
  /// @param c What the machine offers.
  /// @param nothing_yet The reason to give before the first call.
  SwitchedCall(const BackendPolicy& p, const BackendContext& c, const char* nothing_yet) : policy(p), context(c) {
    choice.reason = nothing_yet;
  }

  /// @brief Run a call where the policy says, on the CPU where the device fails.
  /// @tparam OnCpu A function that returns the CPU's pairs.
  /// @tparam OnDevice A function that returns the device's pairs, or nothing in a build without CUDA.
  /// @param operation The operation the policy is asked about.
  /// @param first The number of lines of the first set.
  /// @param second The number of lines of the second set.
  /// @param on_cpu The function for the CPU, called with at least one line on both sides.
  /// @param on_device The function for the device, called so too.
  /// @param no_device_path The reason where `on_device` returns nothing.
  /// @return The pairs, `pairs`.
  template <class OnCpu, class OnDevice>
  const LinePairs& run(const std::string& operation,
                       std::size_t first,
                       std::size_t second,
                       const OnCpu& on_cpu,
                       const OnDevice& on_device,
                       const char* no_device_path) {
    if (first == 0 || second == 0) {
      pairs = LinePairs();
      choice = BackendChoice{Backend::kCpu, "there is no pair of lines"};
      return pairs;
    }
    Workload work;
    work.operation = operation;
    work.pixels = static_cast<std::uint64_t>(first) * second;
    BackendChoice chosen = choose_backend(policy, work, context);

    if (chosen.backend == Backend::kCuda) {
      try {
        if (std::optional<LinePairs> from_device = on_device()) {
          pairs = std::move(*from_device);
          choice = std::move(chosen);
          return pairs;
        }
        chosen = BackendChoice{Backend::kCpu, no_device_path};
      } catch (const std::exception& e) {
        // A device error leaves no half-written result behind: the call runs on the CPU and says why.
        memory.reset();
        chosen = BackendChoice{Backend::kCpu, std::string("the device failed (") + e.what() + "); ran on the CPU"};
      }
    }
    pairs = on_cpu();
    choice = std::move(chosen);
    return pairs;
  }

#if defined(LSFM_WITH_CUDA)
  /// @brief The memory of the policy's device.
  /// @return The pool, made on the first use.
  DeviceMemoryPool& device_memory() {
    if (!memory) memory = std::make_unique<DeviceMemoryPool>(cuda_memory(policy.device));
    return *memory;
  }
#endif
};

}  // namespace detail
}  // namespace lsfm
