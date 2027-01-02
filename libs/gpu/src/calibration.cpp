#include "gpu/calibration.hpp"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

namespace lsfm {

namespace {

constexpr int kFormatVersion = 1;
constexpr const char* kNever = "never";

[[noreturn]] void invalid(const std::string& what) { throw std::runtime_error("not a valid calibration: " + what); }

const nlohmann::json& field(const nlohmann::json& object, const char* name) {
  if (!object.is_object() || !object.contains(name)) invalid(std::string("missing '") + name + "'");
  return object[name];
}

// An integer field of the type's own range: a negative size or a value that does not fit is refused.
template <class Integer>
Integer integer_field(const nlohmann::json& object, const char* name) {
  const nlohmann::json& value = field(object, name);
  // A positive number is read as unsigned: read as signed, a large one would wrap around.
  bool fits = false;
  if (value.is_number_unsigned()) {
    fits = value.get<std::uint64_t>() <= static_cast<std::uint64_t>(std::numeric_limits<Integer>::max());
  } else if (std::is_signed<Integer>::value && value.is_number_integer()) {
    fits = value.get<std::int64_t>() >= static_cast<std::int64_t>(std::numeric_limits<Integer>::min()) &&
           value.get<std::int64_t>() <= static_cast<std::int64_t>(std::numeric_limits<Integer>::max());
  }
  if (!fits) invalid(std::string("'") + name + "' is not an integer in range");
  return value.get<Integer>();
}

double time_field(const nlohmann::json& object, const char* name) {
  const nlohmann::json& value = field(object, name);
  if (!value.is_number()) invalid(std::string("'") + name + "' is not a number");
  const double milliseconds = value.get<double>();
  if (!(std::isfinite(milliseconds) && milliseconds > 0.0))
    invalid(std::string("'") + name + "' is not a positive time");
  return milliseconds;
}

std::string string_field(const nlohmann::json& object, const char* name) {
  const nlohmann::json& value = field(object, name);
  if (!value.is_string()) invalid(std::string("'") + name + "' is not a string");
  return value.get<std::string>();
}

}  // namespace

std::uint64_t find_crossover(std::vector<CalibrationSample> samples) {
  if (samples.empty()) throw std::invalid_argument("a calibration needs at least one sample");
  for (const auto& sample : samples) {
    if (!(std::isfinite(sample.cpu_ms) && sample.cpu_ms > 0.0 && std::isfinite(sample.gpu_ms) && sample.gpu_ms > 0.0)) {
      throw std::invalid_argument("a calibration sample's times must be positive finite numbers");
    }
  }
  std::sort(samples.begin(), samples.end(),
            [](const CalibrationSample& a, const CalibrationSample& b) { return a.pixels < b.pixels; });
  const auto twice =
      std::adjacent_find(samples.begin(), samples.end(),
                         [](const CalibrationSample& a, const CalibrationSample& b) { return a.pixels == b.pixels; });
  if (twice != samples.end()) {
    throw std::invalid_argument("a calibration has two samples of size " + std::to_string(twice->pixels));
  }
  std::uint64_t crossover = kNeverPixels;
  for (auto sample = samples.rbegin(); sample != samples.rend(); ++sample) {
    if (sample->gpu_ms > kGpuWinMargin * sample->cpu_ms) break;
    crossover = sample->pixels;
  }
  return crossover;
}

std::string Calibration::to_json() const {
  nlohmann::json operations = nlohmann::json::object();
  for (const auto& [operation, entry] : entries_) {
    nlohmann::json samples = nlohmann::json::array();
    for (const auto& sample : entry.samples) {
      samples.push_back({{"pixels", sample.pixels}, {"cpu_ms", sample.cpu_ms}, {"gpu_ms", sample.gpu_ms}});
    }
    nlohmann::json min_pixels = kNever;
    if (entry.min_pixels != kNeverPixels) min_pixels = entry.min_pixels;
    operations[operation] = {{"min_pixels", min_pixels}, {"samples", samples}};
  }
  const nlohmann::json document = {
      {"format_version", kFormatVersion},
      {"device", {{"name", device_.name}, {"major", device_.major}, {"minor", device_.minor}}},
      {"operations", operations}};
  return document.dump(2) + "\n";
}

Calibration Calibration::from_json(const std::string& text) {
  nlohmann::json document;
  try {
    document = nlohmann::json::parse(text);
  } catch (const nlohmann::json::exception& error) {
    invalid(error.what());
  }
  if (integer_field<int>(document, "format_version") != kFormatVersion) {
    invalid("its format version is not " + std::to_string(kFormatVersion));
  }
  const nlohmann::json& device_json = field(document, "device");
  CudaDevice device;
  device.name = string_field(device_json, "name");
  device.major = integer_field<int>(device_json, "major");
  device.minor = integer_field<int>(device_json, "minor");
  Calibration calibration(device);
  const nlohmann::json& operations = field(document, "operations");
  if (!operations.is_object()) invalid("'operations' is not an object");
  for (const auto& [operation, entry_json] : operations.items()) {
    CalibrationEntry entry;
    const nlohmann::json& min_pixels = field(entry_json, "min_pixels");
    if (min_pixels.is_string() && min_pixels.get<std::string>() == kNever) {
      entry.min_pixels = kNeverPixels;
    } else if (min_pixels.is_number_unsigned()) {
      entry.min_pixels = min_pixels.get<std::uint64_t>();
    } else {
      invalid("'min_pixels' of '" + operation + "' is neither a size nor \"never\"");
    }
    const nlohmann::json& samples = field(entry_json, "samples");
    if (!samples.is_array()) invalid("'samples' of '" + operation + "' is not an array");
    for (const auto& sample : samples) {
      entry.samples.push_back(
          {integer_field<std::uint64_t>(sample, "pixels"), time_field(sample, "cpu_ms"), time_field(sample, "gpu_ms")});
    }
    // The stored crossover must be the one the samples give: an edited or inconsistent entry would
    // otherwise send every input to the wrong backend.
    std::uint64_t expected = kNeverPixels;
    try {
      expected = find_crossover(entry.samples);
    } catch (const std::invalid_argument& error) {
      invalid("the samples of '" + operation + "': " + error.what());
    }
    if (expected != entry.min_pixels) invalid("'min_pixels' of '" + operation + "' disagrees with its samples");
    calibration.entries_[operation] = std::move(entry);
  }
  return calibration;
}

void Calibration::save(const std::string& path) const {
  const std::filesystem::path file(path);
  std::error_code error;
  if (file.has_parent_path()) std::filesystem::create_directories(file.parent_path(), error);
  std::ofstream out(file);
  out << to_json();
  out.flush();
  if (error || !out) throw std::runtime_error("cannot write the calibration file '" + path + "'");
}

Calibration Calibration::load(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw std::runtime_error("cannot read the calibration file '" + path + "'");
  std::ostringstream text;
  text << in.rdbuf();
  try {
    return from_json(text.str());
  } catch (const std::runtime_error& error) {
    throw std::runtime_error("calibration file '" + path + "': " + error.what());
  }
}

Calibration::Calibration(CudaDevice device) : device_(std::move(device)), entries_() {}

void Calibration::set_samples(const std::string& operation, std::vector<CalibrationSample> samples) {
  CalibrationEntry entry;
  entry.min_pixels = find_crossover(samples);
  std::sort(samples.begin(), samples.end(),
            [](const CalibrationSample& a, const CalibrationSample& b) { return a.pixels < b.pixels; });
  entry.samples = std::move(samples);
  entries_[operation] = std::move(entry);
}

std::optional<std::uint64_t> Calibration::min_pixels(const std::string& operation) const {
  const auto found = entries_.find(operation);
  if (found == entries_.end()) return std::nullopt;
  return found->second.min_pixels;
}

bool Calibration::matches(const CudaDevice& device) const {
  return device_.name == device.name && device_.major == device.major && device_.minor == device.minor;
}

bool Calibration::operator==(const Calibration& other) const {
  return matches(other.device_) && entries_ == other.entries_;
}

std::string default_calibration_path(const EnvironmentLookup& lookup) {
  const auto set = [&lookup](const char* name) -> std::optional<std::string> {
    auto value = lookup(name);
    if (value && value->empty()) return std::nullopt;
    return value;
  };
  if (const auto file = set("LSFM_CALIBRATION")) return *file;
  const std::filesystem::path leaf = std::filesystem::path("lsfm") / "calibration.json";
  if (const auto config = set("XDG_CONFIG_HOME")) return (std::filesystem::path(*config) / leaf).string();
  if (const auto home = set("HOME")) return (std::filesystem::path(*home) / ".config" / leaf).string();
  if (const auto app_data = set("APPDATA")) return (std::filesystem::path(*app_data) / leaf).string();
  return {};
}

std::optional<Calibration> load_active_calibration(const EnvironmentLookup& lookup,
                                                   const std::optional<CudaDevice>& device,
                                                   OnceWarner* warner) {
  if (!device) return std::nullopt;
  const std::string path = default_calibration_path(lookup);
  if (path.empty()) return std::nullopt;
  const auto named = lookup("LSFM_CALIBRATION");
  std::error_code error;
  if ((!named || named->empty()) && !std::filesystem::exists(path, error)) return std::nullopt;
  Calibration calibration = Calibration::load(path);
  if (!calibration.matches(*device)) {
    if (warner != nullptr) {
      warner->warn("calibration-device:" + path, "lsfm: ignoring the calibration '" + path + "', measured on " +
                                                     calibration.device().name + ", because this device is " +
                                                     device->name);
    }
    return std::nullopt;
  }
  return calibration;
}

}  // namespace lsfm
