//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
#include <gpu/calibrate.hpp>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <ostream>
#include <stdexcept>

namespace lsfm {

namespace {

constexpr int kWarmupPasses = 2;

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

double median_ms(SwitchedGradient& gradient, const cv::Mat& img, int repetitions) {
  for (int i = 0; i < kWarmupPasses; ++i) run_pass(gradient, img);
  std::vector<double> times;
  times.reserve(static_cast<std::size_t>(repetitions));
  for (int i = 0; i < repetitions; ++i) {
    const auto start = std::chrono::steady_clock::now();
    run_pass(gradient, img);
    const std::chrono::duration<double, std::milli> elapsed = std::chrono::steady_clock::now() - start;
    times.push_back(elapsed.count());
  }
  std::sort(times.begin(), times.end());
  return times[times.size() / 2];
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

}  // namespace

std::vector<GradientSpec> default_calibration_specs() {
  return {spec_of(GradientKind::kSobel, 3), spec_of(GradientKind::kSobel, 7), spec_of(GradientKind::kScharr, 3),
          spec_of(GradientKind::kGaussian, 7)};
}

std::vector<cv::Size> default_calibration_sizes() {
  return {cv::Size(160, 120),  cv::Size(320, 240),   cv::Size(480, 320),   cv::Size(640, 480),  cv::Size(1024, 768),
          cv::Size(1280, 720), cv::Size(1920, 1080), cv::Size(2560, 1440), cv::Size(3840, 2160)};
}

CalibrationHost machine_calibration_host() {
  CalibrationHost host;
  host.device = [](int index) { return cuda_device(index); };
  host.time = [](const GradientSpec& spec, const cv::Size& size, int repetitions, int device) {
    cv::Mat img(size, CV_8UC1);
    cv::RNG rng(42);
    rng.fill(img, cv::RNG::UNIFORM, 0, 256);

    BackendPolicy cpu_policy;
    cpu_policy.mode = BackendMode::kCpu;
    BackendPolicy cuda_policy;
    cuda_policy.mode = BackendMode::kCuda;
    cuda_policy.device = device;
    BackendContext usable;
    usable.cuda_usable = true;

    SwitchedGradient cpu(spec, cpu_policy, usable);
    SwitchedGradient gpu(spec, cuda_policy, usable);
    CalibrationSample sample;
    sample.pixels = static_cast<std::uint64_t>(size.area());
    sample.cpu_ms = median_ms(cpu, img, repetitions);
    sample.gpu_ms = median_ms(gpu, img, repetitions);
    if (gpu.backend() != Backend::kCuda) {
      throw std::runtime_error("the GPU path did not run for " + gradient_operation(spec) + ": " + gpu.choice().reason);
    }
    return sample;
  };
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

  const std::optional<CudaDevice> device = host.device ? host.device(request.device) : std::nullopt;
  if (!device || !device->compatible || !host.time) {
    throw std::runtime_error("no usable CUDA device " + std::to_string(request.device) + " to calibrate");
  }

  Calibration calibration(*device);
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

int run_calibrate_command(const std::vector<std::string>& args,
                          std::ostream& out,
                          std::ostream& err,
                          const CalibrationHost& host,
                          const EnvironmentLookup& lookup) {
  CalibrationRequest request;
  std::string path;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string& option = args[i];
    if (option != "--device" && option != "--out" && option != "--repetitions" && option != "--sizes") {
      err << "lsfm_gpu_calibrate: unknown option '" << option
          << "'; options are --device N, --out PATH, --repetitions N, --sizes WxH,WxH\n";
      return 2;
    }
    if (i + 1 >= args.size()) {
      err << "lsfm_gpu_calibrate: " << option << " needs a value\n";
      return 2;
    }
    const std::string& value = args[++i];
    if (option == "--out") {
      path = value;
    } else if (option == "--sizes") {
      request.sizes.clear();
      std::size_t start = 0;
      while (start <= value.size()) {
        const std::size_t comma = std::min(value.find(',', start), value.size());
        const auto size = parse_size(value.substr(start, comma - start));
        if (!size) {
          err << "lsfm_gpu_calibrate: '" << value << "' is not a list of WxH sizes\n";
          return 2;
        }
        request.sizes.push_back(*size);
        start = comma + 1;
      }
    } else {
      const auto count = parse_count(value);
      if (!count || (option == "--repetitions" && *count < 1)) {
        err << "lsfm_gpu_calibrate: " << option << " needs a " << (option == "--device" ? "non-negative" : "positive")
            << " integer, not '" << value << "'\n";
        return 2;
      }
      (option == "--device" ? request.device : request.repetitions) = *count;
    }
  }

  if (path.empty()) path = default_calibration_path(lookup);
  if (path.empty()) {
    err << "lsfm_gpu_calibrate: no place to write; pass --out PATH or set LSFM_CALIBRATION\n";
    return 2;
  }

  try {
    const Calibration calibration = calibrate_gradient(request, host);
    calibration.save(path);
    out << "device: " << calibration.device().name << " (compute " << calibration.device().major << "."
        << calibration.device().minor << ")\n";
    for (const auto& [operation, entry] : calibration.entries()) {
      out << operation << ": ";
      if (entry.min_pixels == kNeverPixels) {
        out << "the GPU never wins at the sizes measured\n";
      } else {
        out << "the GPU wins from " << entry.min_pixels << " pixels\n";
      }
    }
    out << "written to " << path << "\n";
  } catch (const std::exception& e) {
    err << "lsfm_gpu_calibrate: " << e.what() << "\n";
    return 1;
  }
  return 0;
}

}  // namespace lsfm
