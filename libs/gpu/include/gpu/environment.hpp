//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file environment.hpp
/// @brief Access to environment variables through a function a test can replace.

#pragma once

#include <functional>
#include <optional>
#include <string>

namespace lsfm {

/// @brief Reads an environment variable: its value, or nothing when it is not set.
using EnvironmentLookup = std::function<std::optional<std::string>(const std::string& name)>;

/// @brief The lookup of the process's own environment.
/// @return A function that reads the variable with the given name from the environment of the process.
[[nodiscard]] EnvironmentLookup process_environment();

}  // namespace lsfm
