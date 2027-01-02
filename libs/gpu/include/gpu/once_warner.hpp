//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file once_warner.hpp
/// @brief A stream that prints each warning once, so a loop over frames reports a fallback once.

#pragma once

#include <mutex>
#include <ostream>
#include <set>
#include <string>

namespace lsfm {

/// @brief Prints each warning, named by a key, once however often it is raised; safe to share between threads.
class OnceWarner {
 public:
  /// @brief Create a warner that prints to a stream.
  /// @param out The stream; it must outlive the warner.
  explicit OnceWarner(std::ostream& out);

  /// @brief A warner owns a mutex and a record of what it printed, so it is not copyable.
  OnceWarner(const OnceWarner&) = delete;

  /// @brief A warner is not assignable, for the reason it is not copyable.
  /// @return The warner assigned to; the function is deleted.
  OnceWarner& operator=(const OnceWarner&) = delete;

  /// @brief Print a warning unless one with the same key was printed before.
  /// @param key What identifies the warning.
  /// @param message The text printed, followed by a newline.
  /// @return True when the message was printed, false when the key had been seen.
  bool warn(const std::string& key, const std::string& message);

  /// @brief The warner of the process, which prints to `std::cerr`.
  /// @return The one shared warner.
  [[nodiscard]] static OnceWarner& standard_error();

 private:
  std::ostream* out_;
  std::mutex mutex_;
  std::set<std::string> seen_;
};

}  // namespace lsfm
