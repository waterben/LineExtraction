/// @file measure_line_stream.cpp
/// @brief Plays frames into a `LineStream` at a camera's rate and prints how long each took to its segments, and
/// to their descriptors where asked for

#include <gpu/line_stream.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdlib>
#include <exception>
#include <iomanip>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

/// @brief What the command line asks for.
struct Arguments {
  double fps = 30;                             ///< @brief The rate of the frames
  int frames = 600;                            ///< @brief How many are measured
  cv::Size size{1920, 1080};                   ///< @brief The size of the synthetic frames
  std::string mode = "auto";                   ///< @brief The mode of the backend policy
  int depth = 2;                               ///< @brief The depth of the stream
  std::optional<lsfm::LbdSpec> descriptors{};  ///< @brief The descriptors to compute
  std::vector<std::string> images{};           ///< @brief Image files to play instead of synthetic frames
};

void print_usage(std::ostream& out) {
  out << "Usage: measure_line_stream [--fps RATE] [--frames N] [--size WxH] [--mode auto|cpu|cuda] [--depth N]\n"
         "                           [--descriptors BxW] [IMAGE...]\n"
         "\n"
         "Plays frames into a LineStream at a camera's rate and prints the time from a frame to its segments: the\n"
         "median, the 95th and 99th percentile and the maximum, the same for the call that hands a frame over,\n"
         "and how many frames found the stream full and were dropped. Before the measured frames one is detected\n"
         "alone, however long it takes, and 30 more run at the rate.\n"
         "\n"
         "  --fps     the frames per second, 30 by default\n"
         "  --frames  how many frames are measured, 600 by default\n"
         "  --size    the size of the synthetic frames, 1920x1080 by default\n"
         "  --mode    where the frames are detected, auto by default\n"
         "  --depth   the most frames in the stream, 2 by default\n"
         "  --descriptors  also compute the LBD descriptor of every segment, with B bands of W rows, such as 9x7;\n"
         "            a time then runs to the descriptors\n"
         "  IMAGE     image files to play in turn instead of the synthetic frames\n";
}

cv::Size parse_size(const std::string& text) {
  const std::size_t cross = text.find('x');
  if (cross == std::string::npos) throw std::invalid_argument("--size needs WxH, got " + text);
  const cv::Size size(std::stoi(text.substr(0, cross)), std::stoi(text.substr(cross + 1)));
  if (size.width < 1 || size.height < 1) throw std::invalid_argument("--size needs a positive size, got " + text);
  return size;
}

lsfm::LbdSpec parse_descriptors(const std::string& text) {
  const std::size_t cross = text.find('x');
  if (cross == std::string::npos) throw std::invalid_argument("--descriptors needs BxW, got " + text);
  return lsfm::LbdSpec{std::stoi(text.substr(0, cross)), std::stoi(text.substr(cross + 1))};
}

Arguments parse(int argc, char** argv) {
  Arguments arguments;
  for (int i = 1; i < argc; ++i) {
    const std::string name = argv[i];
    if (name.rfind("--", 0) != 0) {
      arguments.images.push_back(name);
      continue;
    }
    if (i + 1 == argc) throw std::invalid_argument(name + " needs a value");
    const std::string value = argv[++i];
    if (name == "--fps") {
      arguments.fps = std::stod(value);
      if (!(arguments.fps > 0)) throw std::invalid_argument("--fps needs a rate above 0");
    } else if (name == "--frames") {
      arguments.frames = std::stoi(value);
      if (arguments.frames < 1) throw std::invalid_argument("--frames needs at least one frame");
    } else if (name == "--size") {
      arguments.size = parse_size(value);
    } else if (name == "--mode") {
      arguments.mode = value;
    } else if (name == "--depth") {
      arguments.depth = std::stoi(value);
    } else if (name == "--descriptors") {
      arguments.descriptors = parse_descriptors(value);
    } else {
      throw std::invalid_argument("unknown option " + name);
    }
  }
  return arguments;
}

/// @brief Views of a scene of random strokes that moves by a few pixels from frame to frame.
std::vector<cv::Mat> synthetic_frames(const cv::Size& size) {
  constexpr int kFrames = 16;
  constexpr int kStep = 6;
  constexpr int kPixelsPerStroke = 4000;
  const cv::Size whole(size.width + kFrames * kStep, size.height);
  cv::Mat scene(whole, CV_8UC1, cv::Scalar(128));
  cv::RNG rng(42);
  for (int i = 0; i != whole.area() / kPixelsPerStroke + 1; ++i) {
    const cv::Point start(rng.uniform(0, whole.width), rng.uniform(0, whole.height));
    const cv::Point step(rng.uniform(-120, 121), rng.uniform(-120, 121));
    cv::line(scene, start, start + step, cv::Scalar(rng.uniform(0, 256)), rng.uniform(1, 6), cv::LINE_8);
  }
  std::vector<cv::Mat> frames;
  for (int i = 0; i != kFrames; ++i) {
    cv::Mat noise(size, CV_8UC1);
    rng.fill(noise, cv::RNG::UNIFORM, 0, 9);
    frames.push_back(scene(cv::Rect(cv::Point(i * kStep, 0), size)) + noise);
  }
  return frames;
}

std::vector<cv::Mat> read_frames(const std::vector<std::string>& names) {
  std::vector<cv::Mat> frames;
  for (const std::string& name : names) {
    frames.push_back(cv::imread(name, cv::IMREAD_GRAYSCALE));
    if (frames.back().empty()) throw std::runtime_error("cannot read the image " + name);
  }
  return frames;
}

/// @brief The smallest of the sorted values that at least a share of them does not exceed.
double percentile(const std::vector<double>& sorted, double share) {
  const auto rank = static_cast<std::size_t>(std::ceil(share * static_cast<double>(sorted.size())));
  return sorted[std::max<std::size_t>(rank, 1) - 1];
}

void print_times(const std::string& name, std::vector<double> times) {
  std::cout << std::left << std::setw(21) << name << std::right;
  if (times.empty()) {
    std::cout << "  no frame\n";
    return;
  }
  std::sort(times.begin(), times.end());
  for (const double share : {0.5, 0.95, 0.99, 1.0}) std::cout << std::setw(9) << percentile(times, share);
  std::cout << "\n";
}

/// @brief What happened to the measured frames.
struct Measured {
  std::vector<double> latency{};  ///< @brief The milliseconds from the call of `push` to the segments, per frame taken
  std::vector<double> push{};     ///< @brief The milliseconds of the call of `push`, per frame taken
  int dropped = 0;                ///< @brief The frames that found the stream full
  int on_device = 0;              ///< @brief The frames detected on the device
  int described_on_device = 0;    ///< @brief The frames whose descriptors were computed on the device
  std::size_t segments = 0;       ///< @brief The segments of all frames
  std::string reason{};           ///< @brief Why the last frame ran where it did
};

Measured play(const Arguments& arguments, const std::vector<cv::Mat>& frames) {
  constexpr int kWarmUp = 30;
  lsfm::BackendPolicy policy;
  policy.mode = lsfm::parse_backend_mode(arguments.mode);
  lsfm::LineStreamSettings settings;
  settings.depth = arguments.depth;
  settings.descriptors = arguments.descriptors;
  lsfm::LineStream<float> stream(settings, policy);

  Measured measured;
  std::vector<bool> is_measured;  // by the number of the frame
  const auto take = [&] {
    const auto lines = stream.pop();
    if (!lines || !is_measured[static_cast<std::size_t>(lines->frame)]) return;
    measured.latency.push_back(lines->milliseconds);
    measured.segments += lines->segments.size();
    measured.on_device += lines->choice.backend == lsfm::Backend::kCuda ? 1 : 0;
    if (arguments.descriptors) {
      measured.described_on_device += lines->descriptor_choice.backend == lsfm::Backend::kCuda ? 1 : 0;
    }
    measured.reason = lines->choice.reason;
  };

  // The first frame waits for the driver to compile the kernels, seconds where the build has no code for the card.
  if (stream.push(frames.front())) is_measured.push_back(false);
  take();

  const auto interval = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1 / arguments.fps));
  Clock::time_point due = Clock::now();
  for (int i = 0; i != kWarmUp + arguments.frames; ++i, due += interval) {
    std::this_thread::sleep_until(due);
    while (stream.ready()) take();
    const Clock::time_point start = Clock::now();
    const bool taken = stream.push(frames[static_cast<std::size_t>(i) % frames.size()]);
    const double milliseconds = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    if (taken) is_measured.push_back(i >= kWarmUp);
    if (i < kWarmUp) continue;
    if (taken) {
      measured.push.push_back(milliseconds);
    } else {
      ++measured.dropped;
    }
  }
  while (stream.pending() > 0) take();
  return measured;
}

int run(const Arguments& arguments) {
  const std::vector<cv::Mat> frames =
      arguments.images.empty() ? synthetic_frames(arguments.size) : read_frames(arguments.images);
  const Measured measured = play(arguments, frames);
  std::cout << arguments.frames << " frames of " << frames.front().cols << "x" << frames.front().rows << " at "
            << arguments.fps << " per second, " << std::fixed << std::setprecision(2) << 1000 / arguments.fps
            << " ms each; depth " << arguments.depth << "\n"
            << measured.on_device << " detected on the device, " << measured.latency.size() - measured.on_device
            << " on the CPU, " << measured.dropped << " dropped\n";
  if (!measured.latency.empty()) {
    std::cout << measured.segments / measured.latency.size() << " segments per frame; last frame: " << measured.reason
              << "\n";
  }
  if (arguments.descriptors) {
    std::cout << "descriptors of " << measured.described_on_device << " frames computed on the device\n";
  }
  std::cout << "\nmilliseconds            median      p95      p99      max\n";
  print_times(arguments.descriptors ? "frame to descriptors" : "frame to segments", measured.latency);
  print_times("call of push", measured.push);
  return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc == 2 && std::string(argv[1]) == "--help") {
      print_usage(std::cout);
      return EXIT_SUCCESS;
    }
    return run(parse(argc, argv));
  } catch (const std::exception& e) {
    std::cerr << "measure_line_stream: " << e.what() << "\n\n";
    print_usage(std::cerr);
    return EXIT_FAILURE;
  }
}
