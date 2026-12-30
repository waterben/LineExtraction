/// @file rcmg_eval.cpp
/// @brief Run time of the color morphological gradient (RCMG), and its magnitudes to compare.
///
/// Usage: rcmg_eval [image [folder [reference]]]
///
/// Without an image, or with `-`, it takes the photo 101085 of BSDS500, which Bazel fetches.
/// The image is scaled to 512 x 512 pixels and every time is the median of 5 runs on one
/// thread. With a folder, the magnitudes are written into it, one file per setting. With a
/// reference folder that another version of the gradient wrote, the share of pixels with the
/// same magnitude is printed. It leaves out the pixels closer to the border than half the
/// window, and the last row above that, which the version before the rewrite left at zero.

#include "bsds500.hpp"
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
void run(const cv::Mat& image, int mask, int rejected, const std::string& folder, const std::string& reference) {
  lsfm::RCMGradient<uchar, Channels> gradient(mask, rejected);
  std::vector<double> ms;
  for (int i = 0; i != kRepeats; ++i) {
    const auto start = std::chrono::steady_clock::now();
    gradient.process(image);
    ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count());
  }
  std::sort(ms.begin(), ms.end());
  std::printf("%-5s mask %d rejected %d: %8.1f ms", Channels == 1 ? "gray" : "color", mask, rejected,
              ms[ms.size() / 2]);

  const cv::Mat magnitude = gradient.magnitude().clone();
  const std::string file =
      "/magnitude_" + std::to_string(Channels) + "_" + std::to_string(mask) + "_" + std::to_string(rejected);
  const auto bytes = static_cast<std::streamsize>(magnitude.total() * magnitude.elemSize());
  if (!folder.empty()) {
    std::ofstream out(folder + file, std::ios::binary);
    out.write(reinterpret_cast<const char*>(magnitude.data), bytes);
  }
  if (!reference.empty()) {
    cv::Mat other(magnitude.size(), magnitude.type());
    std::ifstream in(reference + file, std::ios::binary);
    if (in.read(reinterpret_cast<char*>(other.data), bytes)) {
      const int border = mask / 2;
      const cv::Rect inner(border, border, magnitude.cols - 2 * border, magnitude.rows - 2 * border - 1);
      const int differ = cv::countNonZero(magnitude(inner) != other(inner));
      std::printf(", %6.2f %% equal", 100.0 - 100.0 * differ / inner.area());
    } else {
      std::printf(", no reference");
    }
  }
  std::printf("\n");
}

}  // namespace

int main(int argc, char** argv) {
  if (argc > 4) {
    std::fprintf(stderr, "usage: %s [image [folder [reference]]]\n", argv[0]);
    return 1;
  }
  cv::setNumThreads(1);
  const std::string path =
      argc > 1 && std::string(argv[1]) != "-" ? std::string(argv[1]) : (bsds500_val(argv[0]) / "101085.jpg").string();
  cv::Mat color = cv::imread(path, cv::IMREAD_COLOR);
  if (color.empty()) {
    std::fprintf(stderr, "cannot read %s\n", path.c_str());
    return 1;
  }
  cv::resize(color, color, cv::Size(512, 512), 0, 0, cv::INTER_AREA);
  cv::Mat gray;
  cv::cvtColor(color, gray, cv::COLOR_BGR2GRAY);

  const std::string folder = argc > 2 ? argv[2] : "";
  const std::string reference = argc > 3 ? argv[3] : "";
  constexpr int settings[][2] = {{3, 0}, {3, 1}, {3, 2}, {5, 0}, {5, 3}, {7, 0}, {7, 4}};
  for (const auto& setting : settings) {
    run<1>(gray, setting[0], setting[1], folder, reference);
    run<3>(color, setting[0], setting[1], folder, reference);
  }
  return 0;
}
