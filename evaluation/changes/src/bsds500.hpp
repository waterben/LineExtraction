/// @file bsds500.hpp
/// @brief Where Bazel put the validation photos of BSDS500, which the programs that need them have as data.

#pragma once

#include "tools/cpp/runfiles/runfiles.h"

#include <filesystem>
#include <memory>
#include <string>

/// @brief The folder of the 100 validation photos, or an empty path outside a Bazel run.
inline std::filesystem::path bsds500_val(const char* argv0) {
  std::string error;
  const std::unique_ptr<bazel::tools::cpp::runfiles::Runfiles> runfiles(
      bazel::tools::cpp::runfiles::Runfiles::Create(argv0, &error));
  if (!runfiles) return {};
  return runfiles->Rlocation("bsds500/BSDS500/data/images/val");
}
