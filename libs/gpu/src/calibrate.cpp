//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/calibrate.hpp>
#include <gpu/matcher.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <ostream>
#include <stdexcept>

namespace lsfm {

namespace {

constexpr int kWarmupPasses = 2;

/// @brief The largest descriptor count the command accepts: the CPU matcher holds 16 bytes per pair, 6.4 GB at it.
constexpr int kMaxMatchingCount = 20000;

GradientSpec spec_of(GradientKind kind, int kernel_size) {
  GradientSpec spec;
  spec.kind = kind;
  spec.kernel_size = kernel_size;
  return spec;
}

/// @brief One pass the way a caller with a host image runs it: process and read every result.
void run_pass(SwitchedGradient& gradient, const cv::Mat& img) {
  gradient.process(img);
  cv::Mat gx;
  cv::Mat gy;
  gradient.directionals(gx, gy);
  const cv::Mat mag = gradient.magnitude();
  const cv::Mat dir = gradient.direction();
  if (gx.empty() || gy.empty() || mag.empty() || dir.empty()) {
    throw std::runtime_error("the gradient returned an empty result");
  }
}

/// @brief One pass the way a caller with host descriptors runs it; the graph is on the host when `match` returns.
void run_pass(SwitchedMatcher& matcher, const cv::Mat& queries, const cv::Mat& candidates) {
  if (matcher.match(queries, candidates).distances.empty()) {
    throw std::runtime_error("the matcher returned an empty result");
  }
}

/// @brief Refuse a pass that fell back to the CPU, whose time would count as the GPU's.
template <class Switched>
void require_cuda(const Switched& gpu, const std::string& operation) {
  if (gpu.backend() != Backend::kCuda) {
    throw std::runtime_error("the GPU path did not run for " + operation + ": " + gpu.choice().reason);
  }
}

/// @brief The median time of a pass, after the warm-up passes.
template <class Pass>
double median_ms(const Pass& pass, int repetitions) {
  for (int i = 0; i < kWarmupPasses; ++i) pass();
  std::vector<double> times;
  times.reserve(static_cast<std::size_t>(repetitions));
  for (int i = 0; i < repetitions; ++i) {
    const auto start = std::chrono::steady_clock::now();
    pass();
    const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
    times.push_back(elapsed.count());
  }
  std::sort(times.begin(), times.end());
  return times[times.size() / 2];
}

/// @brief Random descriptors of unit length, one per row.
cv::Mat unit_descriptors(int count, int size, cv::RNG& rng) {
  cv::Mat descriptors(count, size, CV_32FC1);
  rng.fill(descriptors, cv::RNG::UNIFORM, -1.0, 1.0);
  for (int row = 0; row != count; ++row) {
    cv::Mat descriptor = descriptors.row(row);
    cv::normalize(descriptor, descriptor);
  }
  return descriptors;
}

/// @brief The policies and the context that force each backend on a device.
struct Forced {
  BackendPolicy cpu{};
  BackendPolicy cuda{};
  BackendContext usable{};
};

Forced forced_backends(int device) {
  Forced forced;
  forced.cpu.mode = BackendMode::kCpu;
  forced.cuda.mode = BackendMode::kCuda;
  forced.cuda.device = device;
  forced.usable.cuda_usable = true;
  return forced;
}

CalibrationSample time_gradient(const GradientSpec& spec, const cv::Size& size, int repetitions, int device) {
  cv::Mat img(size, CV_8UC1);
  cv::RNG rng(42);
  rng.fill(img, cv::RNG::UNIFORM, 0, 256);

  const Forced forced = forced_backends(device);
  SwitchedGradient cpu(spec, forced.cpu, forced.usable);
  SwitchedGradient gpu(spec, forced.cuda, forced.usable);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(size.area());
  sample.cpu_ms = median_ms([&] { run_pass(cpu, img); }, repetitions);
  sample.gpu_ms = median_ms(
      [&] {
        run_pass(gpu, img);
        require_cuda(gpu, gpu.operation());
      },
      repetitions);
  return sample;
}

CalibrationSample time_matcher(int descriptor_size, int count, int repetitions, int device) {
  cv::RNG rng(42);
  const cv::Mat queries = unit_descriptors(count, descriptor_size, rng);
  const cv::Mat candidates = unit_descriptors(count, descriptor_size, rng);

  MatcherSpec spec;
  spec.k = kCalibrationNeighbors;
  const std::string operation = matcher_operation(descriptor_size);
  const Forced forced = forced_backends(device);
  SwitchedMatcher cpu(spec, forced.cpu, forced.usable);
  SwitchedMatcher gpu(spec, forced.cuda, forced.usable);
  CalibrationSample sample;
  sample.pixels = static_cast<std::uint64_t>(count) * static_cast<std::uint64_t>(count);
  sample.cpu_ms = median_ms([&] { run_pass(cpu, queries, candidates); }, repetitions);
  sample.gpu_ms = median_ms(
      [&] {
        run_pass(gpu, queries, candidates);
        require_cuda(gpu, operation);
      },
      repetitions);
  return sample;
}

/// @brief The device to calibrate; refuse to go on without it and a timer.
CudaDevice usable_device(const CalibrationHost& host, int index, bool has_timer) {
  const std::optional<CudaDevice> device = host.device ? host.device(index) : std::nullopt;
  if (!device || !device->compatible || !has_timer) {
    throw std::runtime_error("no usable CUDA device " + std::to_string(index) + " to calibrate");
  }
  return *device;
}

std::optional<cv::Size> parse_size(const std::string& text) {
  const auto x = text.find('x');
  if (x == std::string::npos) return std::nullopt;
  int width = 0;
  int height = 0;
  const char* begin = text.data();
  const char* middle = begin + x;
  const char* end = begin + text.size();
  if (std::from_chars(begin, middle, width).ptr != middle || std::from_chars(middle + 1, end, height).ptr != end) {
    return std::nullopt;
  }
  if (width < 1 || height < 1 || static_cast<long long>(width) * height > 100000000LL) return std::nullopt;
  return cv::Size(width, height);
}

std::optional<int> parse_count(const std::string& text) {
  int value = 0;
  const char* end = text.data() + text.size();
  if (text.empty() || std::from_chars(text.data(), end, value).ptr != end || value < 0) return std::nullopt;
  return value;
}

std::optional<int> parse_descriptor_count(const std::string& text) {
  const std::optional<int> count = parse_count(text);
  if (!count || *count < 1 || *count > kMaxMatchingCount) return std::nullopt;
  return count;
}

/// @brief The values of a comma-separated list, or nothing where one of them does not parse.
template <class Value>
std::optional<std::vector<Value>> parse_list(const std::string& text,
                                             std::optional<Value> (*parse)(const std::string&)) {
  std::vector<Value> values;
  std::size_t start = 0;
  while (start <= text.size()) {
    const std::size_t comma = std::min(text.find(',', start), text.size());
    const std::optional<Value> value = parse(text.substr(start, comma - start));
    if (!value) return std::nullopt;
    values.push_back(*value);
    start = comma + 1;
  }
  return values;
}

/// @brief Set the field of an option's value; on a value that does not parse, say why and return false.
bool apply_option(const std::string& option,
                  const std::string& value,
                  CalibrationRequest& request,
                  std::string& path,
                  std::ostream& err) {
  if (option == "--out") {
    path = value;
  } else if (option == "--sizes") {
    auto sizes = parse_list(value, parse_size);
    if (!sizes) {
      err << "lsfm_gpu_calibrate: '" << value << "' is not a list of WxH sizes\n";
      return false;
    }
    request.sizes = std::move(*sizes);
  } else if (option == "--counts") {
    auto counts = parse_list(value, parse_descriptor_count);
    if (!counts) {
      err << "lsfm_gpu_calibrate: '" << value << "' is not a list of descriptor counts from 1 to " << kMaxMatchingCount
          << "\n";
      return false;
    }
    request.counts = std::move(*counts);
  } else {
    const auto count = parse_count(value);
    if (!count || (option == "--repetitions" && *count < 1)) {
      err << "lsfm_gpu_calibrate: " << option << " needs a " << (option == "--device" ? "non-negative" : "positive")
          << " integer, not '" << value << "'\n";
      return false;
    }
    (option == "--device" ? request.device : request.repetitions) = *count;
  }
  return true;
}

/// @brief Print the device and, per operation, its crossover in the unit of its sizes.
void report(const Calibration& calibration, std::ostream& out) {
  out << "device: " << calibration.device().name << " (compute " << calibration.device().major << "."
      << calibration.device().minor << ")\n";
  for (const auto& [operation, entry] : calibration.entries()) {
    out << operation << ": ";
    if (entry.min_pixels == kNeverPixels) {
      out << "the GPU never wins at the sizes measured\n";
    } else {
      const bool matching = operation.rfind("match.", 0) == 0;
      out << "the GPU wins from " << entry.min_pixels << (matching ? " descriptor pairs\n" : " pixels\n");
    }
  }
}

}  // namespace

std::vector<GradientSpec> default_calibration_specs() {
  return {spec_of(GradientKind::kSobel, 3), spec_of(GradientKind::kSobel, 7), spec_of(GradientKind::kScharr, 3),
          spec_of(GradientKind::kGaussian, 7)};
}

std::vector<cv::Size> default_calibration_sizes() {
  return {cv::Size(160, 120),  cv::Size(320, 240),   cv::Size(480, 320),   cv::Size(640, 480),  cv::Size(1024, 768),
          cv::Size(1280, 720), cv::Size(1920, 1080), cv::Size(2560, 1440), cv::Size(3840, 2160)};
}

std::vector<int> default_matching_counts() { return {50, 100, 250, 500, 1000, 2000, 4000}; }

CalibrationHost machine_calibration_host() {
  CalibrationHost host;
  host.device = [](int index) { return cuda_device(index); };
  host.time = time_gradient;
  host.time_matching = time_matcher;
  return host;
}

Calibration calibrate_gradient(const CalibrationRequest& request, const CalibrationHost& host) {
  if (request.repetitions < 1) throw std::invalid_argument("the number of repetitions must be at least 1");
  const std::vector<GradientSpec> specs = request.specs.empty() ? default_calibration_specs() : request.specs;
  const std::vector<cv::Size> sizes = request.sizes.empty() ? default_calibration_sizes() : request.sizes;
  for (const cv::Size& size : sizes) {
    if (static_cast<long long>(size.width) * size.height < 1)
      throw std::invalid_argument("an image size has no pixels");
  }

  Calibration calibration(usable_device(host, request.device, static_cast<bool>(host.time)));
  for (const GradientSpec& spec : specs) {
    std::vector<CalibrationSample> samples;
    samples.reserve(sizes.size());
    for (const cv::Size& size : sizes) {
      samples.push_back(host.time(spec, size, request.repetitions, request.device));
    }
    calibration.set_samples(gradient_operation(spec), std::move(samples));
  }
  return calibration;
}

Calibration calibrate_matching(const CalibrationRequest& request, const CalibrationHost& host) {
  if (request.repetitions < 1) throw std::invalid_argument("the number of repetitions must be at least 1");
  const std::vector<int> counts = request.counts.empty() ? default_matching_counts() : request.counts;
  if (std::any_of(counts.begin(), counts.end(), [](int count) { return count < 1; })) {
    throw std::invalid_argument("a descriptor count must be at least 1");
  }

  Calibration calibration(usable_device(host, request.device, static_cast<bool>(host.time_matching)));
  std::vector<CalibrationSample> samples;
  samples.reserve(counts.size());
  for (const int count : counts) {
    samples.push_back(host.time_matching(kCalibrationDescriptorSize, count, request.repetitions, request.device));
  }
  calibration.set_samples(matcher_operation(kCalibrationDescriptorSize), std::move(samples));
  return calibration;
}

int run_calibrate_command(const std::vector<std::string>& args,
                          std::ostream& out,
                          std::ostream& err,
                          const CalibrationHost& host,
                          const EnvironmentLookup& lookup) {
  CalibrationRequest request;
  std::string path;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& option = args[i];
    if (option != "--device" && option != "--out" && option != "--repetitions" && option != "--sizes" &&
        option != "--counts") {
      err << "lsfm_gpu_calibrate: unknown option '" << option
          << "'; options are --device N, --out PATH, --repetitions N, --sizes WxH,WxH, --counts N,N\n";
      return 2;
    }
    if (i + 1 >= args.size()) {
      err << "lsfm_gpu_calibrate: " << option << " needs a value\n";
      return 2;
    }
    if (!apply_option(option, args[++i], request, path, err)) return 2;
  }

  if (path.empty()) path = default_calibration_path(lookup);
  if (path.empty()) {
    err << "lsfm_gpu_calibrate: no place to write; pass --out PATH or set LSFM_CALIBRATION\n";
    return 2;
  }

  try {
    Calibration calibration = calibrate_gradient(request, host);
    if (host.time_matching) {
      const Calibration matching = calibrate_matching(request, host);
      for (const auto& [operation, entry] : matching.entries()) calibration.set_samples(operation, entry.samples);
    }
    calibration.save(path);
    report(calibration, out);
    out << "written to " << path << "\n";
  } catch (const std::exception& e) {
    err << "lsfm_gpu_calibrate: " << e.what() << "\n";
    return 1;
  }
  return 0;
}

}  // namespace lsfm
