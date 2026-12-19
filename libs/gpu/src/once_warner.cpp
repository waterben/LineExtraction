#include "gpu/once_warner.hpp"

#include <iostream>

namespace lsfm {

OnceWarner::OnceWarner(std::ostream& out) : out_(&out), mutex_(), seen_() {}

bool OnceWarner::warn(const std::string& key, const std::string& message) {
  const std::lock_guard<std::mutex> lock(mutex_);
  if (!seen_.insert(key).second) return false;
  *out_ << message << '\n';
  return true;
}

OnceWarner& OnceWarner::standard_error() {
  static OnceWarner warner(std::cerr);
  return warner;
}

}  // namespace lsfm
