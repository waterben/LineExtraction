#include "gpu/backend.hpp"

#include "gpu/calibration.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

namespace lsfm {

namespace {

std::string lower_case(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

[[noreturn]] void bad_variable(const std::string& name, const std::string& value, const std::string& expected) {
  throw std::invalid_argument("environment variable " + name + " is '" + value + "', expected " + expected);
}

// A non-negative integer no larger than `limit`; digits only, so a sign, a space or a suffix is refused.
std::uint64_t parse_count(const std::string& name, const std::string& value, std::uint64_t limit) {
  std::uint64_t number = 0;
  const char* const end = value.data() + value.size();
  const auto [stop, error] = std::from_chars(value.data(), end, number);
  if (value.empty() || error != std::errc() || stop != end || number > limit) {
    bad_variable(name, value, "a non-negative integer of at most " + std::to_string(limit));
  }
  return number;
}

// Line pairs from which the GPU wins on a GTX 1060, copies included.
constexpr std::pair<const char*, std::uint64_t> kOwnMinPixels[] = {
    {"filter.motion", 1000000},
    {"filter.stereo", 1000000},
    {"match.motion", 100000},
    {"match.stereo", 100000},
};

}  // namespace

std::uint64_t default_min_pixels(const std::string& operation) {
  for (const auto& [name, threshold] : kOwnMinPixels) {
    if (operation == name) return threshold;
  }
  return kDefaultMinPixels;
}

std::string to_string(BackendMode mode) {
  switch (mode) {
    case BackendMode::kCpu:
      return "cpu";
    case BackendMode::kCuda:
      return "cuda";
    case BackendMode::kAuto:
      break;
  }
  return "auto";
}

BackendMode parse_backend_mode(const std::string& name) {
  const std::string lower = lower_case(name);
  if (lower == "auto") return BackendMode::kAuto;
  if (lower == "cpu") return BackendMode::kCpu;
  if (lower == "cuda") return BackendMode::kCuda;
  throw std::invalid_argument("unknown backend mode '" + name + "', expected auto, cpu or cuda");
}

BackendPolicy BackendPolicy::from_environment() { return from_environment(process_environment()); }

BackendPolicy BackendPolicy::from_environment(const EnvironmentLookup& lookup) {
  BackendPolicy policy;
  if (const auto mode = lookup("LSFM_BACKEND")) {
    try {
      policy.mode = parse_backend_mode(*mode);
    } catch (const std::invalid_argument&) {
      bad_variable("LSFM_BACKEND", *mode, "auto, cpu or cuda");
    }
  }
  if (const auto pixels = lookup("LSFM_MIN_PIXELS")) {
    policy.min_pixels = parse_count("LSFM_MIN_PIXELS", *pixels, std::numeric_limits<std::uint64_t>::max());
  }
  if (const auto device = lookup("LSFM_CUDA_DEVICE")) {
    policy.device = static_cast<int>(parse_count("LSFM_CUDA_DEVICE", *device, std::numeric_limits<int>::max()));
  }
  return policy;
}

BackendChoice choose_backend(const BackendPolicy& policy, const Workload& work, const BackendContext& context) {
  BackendChoice choice;
  switch (policy.mode) {
    case BackendMode::kCpu:
      choice.reason = "mode cpu";
      return choice;
    case BackendMode::kCuda:
      if (context.cuda_usable) {
        choice.backend = Backend::kCuda;
        choice.reason = "mode cuda";
      } else {
        choice.reason = "mode cuda requested but CUDA is unavailable";
        if (context.warner != nullptr) {
          context.warner->warn("cuda-unavailable",
                               "lsfm: CUDA was requested but is unavailable (no CUDA build or no usable device); "
                               "using the CPU");
        }
      }
      return choice;
    case BackendMode::kAuto:
      break;
  }
  if (!context.cuda_usable) {
    choice.reason = "mode auto without a usable CUDA device";
  } else if (work.on_device) {
    choice.backend = Backend::kCuda;
    choice.reason = "mode auto, input already on the GPU";
  } else {
    const std::optional<std::uint64_t> calibrated =
        context.calibration != nullptr ? context.calibration->min_pixels(work.operation) : std::nullopt;
    std::uint64_t threshold = policy.min_pixels;
    std::string source = "min_pixels";
    if (calibrated.has_value()) {
      threshold = *calibrated;
      source = "calibrated crossover";
    } else if (policy.min_pixels == kDefaultMinPixels && default_min_pixels(work.operation) != kDefaultMinPixels) {
      threshold = default_min_pixels(work.operation);
      source = "operation's default threshold";
    }
    if (calibrated.has_value() && threshold == kNeverPixels) {
      choice.reason = "mode auto, the calibration found no size where the GPU is faster";
    } else if (work.pixels >= threshold) {
      choice.backend = Backend::kCuda;
      choice.reason = "mode auto, the size " + std::to_string(work.pixels) + " reaches the " + source + " " +
                      std::to_string(threshold);
    } else {
      choice.reason = "mode auto, the size " + std::to_string(work.pixels) + " is below the " + source + " " +
                      std::to_string(threshold);
    }
  }
  return choice;
}

BackendChoice choose_backend(const BackendPolicy& policy, const Workload& work) {
  return choose_backend(policy, work, BackendContext::detect(policy));
}

BackendContext BackendContext::detect(const BackendPolicy& policy) {
  BackendContext context;
  context.warner = &OnceWarner::standard_error();
  if (policy.mode == BackendMode::kCpu) return context;

  struct Detected {
    bool usable = false;
    std::optional<Calibration> calibration{};
  };
  static std::mutex mutex;
  static std::map<std::pair<int, bool>, Detected> detected;  // node-based, so a pointer into it stays valid
  const std::lock_guard<std::mutex> lock(mutex);
  const std::pair<int, bool> key(policy.device, policy.mode == BackendMode::kAuto);
  auto found = detected.find(key);
  if (found == detected.end()) {
    Detected fresh;
    const std::optional<CudaDevice> device = cuda_device(policy.device);
    fresh.usable = device.has_value() && device->compatible;
    // Mode cuda forces the GPU whatever a calibration says, so a calibration file is not even read for it.
    if (policy.mode == BackendMode::kAuto) {
      fresh.calibration =
          load_active_calibration(process_environment(), fresh.usable ? device : std::nullopt, context.warner);
    }
    found = detected.emplace(key, std::move(fresh)).first;
  }
  const Detected& known = found->second;
  context.cuda_usable = known.usable;
  if (known.calibration) context.calibration = &*known.calibration;
  return context;
}

}  // namespace lsfm
