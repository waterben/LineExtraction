#include "gpu/environment.hpp"

#include <cstdlib>

namespace lsfm {

EnvironmentLookup process_environment() {
  return [](const std::string& name) -> std::optional<std::string> {
    // The C library's boundary: getenv returns null for a variable that is not set.
    const char* value = std::getenv(name.c_str());  // NOLINT(concurrency-mt-unsafe)
    if (value == nullptr) return std::nullopt;
    return std::string(value);
  };
}

}  // namespace lsfm
