/// @file rcmg_eval.cpp
/// @brief Run time of the color morphological gradient (RCMG), and its magnitudes to compare.
///
/// Usage: rcmg_eval <image> [folder]
///
/// The image is scaled to 512 x 512 pixels and every time is the median of 5 runs on one
/// thread. With a folder, the magnitudes are written into it as raw bytes, one file per
/// setting, so that the output of two versions of the gradient can be compared.

#include <imgproc/rcmg.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

constexpr int kRepeats = 5;

template <int Channels>
void run(const cv::Mat& image, int mask, int rejected, const std::string& folder) {
  lsfm::RCMGradient<uchar, Channels> gradient(mask, rejected);
  std::vector<double> ms;
  for (int i = 0; i != kRepeats; ++i) {
    const auto start = std::chrono::steady_clock::now();
    gradient.process(image);
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
  }
  std::sort(ms.begin(), ms.end());
  std::printf("%-5s mask %d rejected %d: %8.1f ms\n", Channels == 1 ? "gray" : "color", mask, rejected,
              ms[ms.size() / 2]);
  if (folder.empty()) return;

  const cv::Mat magnitude = gradient.magnitude().clone();
  std::ofstream out(
      folder + "/magnitude_" + std::to_string(Channels) + "_" + std::to_string(mask) + "_" + std::to_string(rejected),
      std::ios::binary);
  out.write(reinterpret_cast<const char*>(magnitude.data),
            static_cast<std::streamsize>(magnitude.total() * magnitude.elemSize()));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <image> [folder]\n", argv[0]);
    return 1;
  }
  cv::setNumThreads(1);
  cv::Mat color = cv::imread(argv[1], cv::IMREAD_COLOR);
  if (color.empty()) {
    std::fprintf(stderr, "cannot read %s\n", argv[1]);
    return 1;
  }
  cv::resize(color, color, cv::Size(512, 512), 0, 0, cv::INTER_AREA);
  cv::Mat gray;
  cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);

  const std::string folder = argc > 2 ? argv[2] : "";
  constexpr int settings[][2] = {{3, 0}, {3, 1}, {3, 2}, {5, 0}, {5, 3}, {7, 0}, {7, 4}};
  for (const auto& setting : settings) {
    run<1>(gray, setting[0], setting[1], folder);
    run<3>(color, setting[0], setting[1], folder);
  }
  return 0;
}
