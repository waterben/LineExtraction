/// @file providers.hpp
/// @brief The GPU benchmark's data providers beyond the file-based ones of
/// libs/eval: reproducible synthetic frames of the drone's sizes, and the
/// ETH3D images tools/scripts/setup_eth3d.sh downloads

#pragma once

#include <eval/cv_performance_task.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace lsfm::perf {

/// @brief The seed every synthetic frame is drawn from
inline constexpr std::uint64_t kSyntheticSeed = 0x4c45u;

/// @brief A reproducible 8-bit grayscale frame with edges at every scale:
/// filled rectangles, ellipses and lines of random gray levels on a gradient
/// background, then integer noise of at most 4 gray levels
///
/// Timing does not depend on the content as long as the frame has edges, so
/// it is drawn at run time rather than stored. Only integer random draws and
/// OpenCV's integer rasterization (cv::LINE_8, whole-degree angles) make it, so
/// the same OpenCV draws the same pixels on every run and machine.
/// @param size The frame's size
/// @param seed The random generator's seed: the same seed and size give the
///        same frame
/// @return The frame, CV_8UC1
inline cv::Mat syntheticFrame(cv::Size size, std::uint64_t seed = kSyntheticSeed) {
  cv::Mat frame(size, CV_8UC1);
  for (int y = 0; y < size.height; ++y) {
    frame.row(y).setTo(cv::Scalar::all(64 + (128 * y) / size.height));
  }
  cv::RNG rng(seed);
  const int shapes = (size.area() / 20000) + 1;  // about the same density at every size
  const int extent = std::max(8, std::min(size.width, size.height) / 6);
  for (int i = 0; i < shapes; ++i) {
    const cv::Point center(rng.uniform(0, size.width), rng.uniform(0, size.height));
    const cv::Scalar gray = cv::Scalar::all(rng.uniform(0, 256));
    const cv::Size half(rng.uniform(4, extent), rng.uniform(4, extent));
    switch (rng.uniform(0, 3)) {
      case 0:
        cv::rectangle(frame, center - cv::Point(half.width, half.height), center + cv::Point(half.width, half.height),
                      gray, cv::FILLED);
        break;
      case 1:
        cv::ellipse(frame, center, half, rng.uniform(0, 180), 0, 360, gray, cv::FILLED, cv::LINE_8);
        break;
      default:
        cv::line(frame, center, center + cv::Point(rng.uniform(-extent, extent), rng.uniform(-extent, extent)), gray,
                 rng.uniform(1, 5), cv::LINE_8);
        break;
    }
  }
  // Integer noise in [-4, 4], added with saturation
  cv::Mat noise(size, CV_16SC1);
  rng.fill(noise, cv::RNG::UNIFORM, -4, 5);
  cv::Mat noisy;
  cv::add(frame, noise, noisy, cv::noArray(), CV_16S);
  noisy.convertTo(frame, CV_8U);
  return frame;
}

/// @brief Provides one synthetic frame of a given size, the same on every
/// rewind and in every provider of that size
class SyntheticFrameProvider : public CVPerformanceDataProvider {
 public:
  /// @brief Construct a provider of one frame
  /// @param size The frame's size
  explicit SyntheticFrameProvider(cv::Size size)
      : CVPerformanceDataProvider("Synthetic-" + std::to_string(size.width) + "x" + std::to_string(size.height)),
        size_(size) {}

  /// @brief Get the frame, once until the next rewind
  /// @param data Output data with the frame and its color copy
  /// @return False once the frame was given
  bool get(CVPerformanceData& data) override {
    if (given_) return false;
    if (frame_.empty()) frame_ = syntheticFrame(size_);
    // A copy: the data shares its pixels with every task it is given to, and
    // a task writing into its input must not change the frame of later runs
    data = CVPerformanceData(name, frame_.clone());
    given_ = true;
    return true;
  }

  /// @brief Provide the frame again
  void rewind() override { given_ = false; }

  /// @brief Drop the drawn frame; the next get draws the same one again
  void clear() override {
    frame_.release();
    given_ = false;
  }

 private:
  cv::Size size_{};
  cv::Mat frame_{};
  bool given_{false};
};

/// @brief The ETH3D images, each named by its scene and file
///
/// A scene's images are all named DSC_xxxx, so the file name alone would give
/// two scenes the same result row; the name is "<scene>/<file>".
class Eth3dProvider : public CVPerformanceDataProvider {
 public:
  /// @brief Collect the images under each scene's images/ directory, subdirectories included
  ///
  /// The ETH3D download keeps them in images/dslr_images_undistorted/.
  /// @param root The ETH3D directory, resources/datasets/ETH3D in a checkout
  explicit Eth3dProvider(const std::filesystem::path& root) : CVPerformanceDataProvider("ETH3D") {
    std::error_code error;
    if (!std::filesystem::is_directory(root, error)) return;
    for (const auto& scene : std::filesystem::directory_iterator(root, error)) {
      const std::filesystem::path images = scene.path() / "images";
      if (!std::filesystem::is_directory(images, error)) continue;
      // Each folder is read on its own, so that the file provider names an image by its file name alone.
      std::vector<std::filesystem::path> folders{images};
      for (const auto& entry : std::filesystem::recursive_directory_iterator(images, error)) {
        if (entry.is_directory(error)) folders.push_back(entry.path());
      }
      std::sort(folders.begin(), folders.end());
      for (const auto& folder : folders) {
        auto files = std::make_shared<FileCVPerformanceDataProvider>(folder, "ETH3D", false);
        scenes_.emplace_back(scene.path().filename().string(), std::move(files));
      }
    }
    std::stable_sort(scenes_.begin(), scenes_.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  }

  /// @brief The next image, named "<scene>/<file>"
  /// @param data Output image
  /// @return False once every scene is depleted
  bool get(CVPerformanceData& data) override {
    while (current_ < scenes_.size()) {
      if (scenes_[current_].second->get(data)) {
        data.name = scenes_[current_].first + "/" + data.name;
        return true;
      }
      ++current_;
    }
    return false;
  }

  /// @brief Start again at the first image of the first scene
  void rewind() override {
    for (auto& scene : scenes_) scene.second->rewind();
    current_ = 0;
  }

  /// @brief Drop every scene
  void clear() override {
    scenes_.clear();
    current_ = 0;
  }

 private:
  std::vector<std::pair<std::string, std::shared_ptr<FileCVPerformanceDataProvider>>> scenes_{};
  std::size_t current_{0};
};

/// @brief The ETH3D images tools/scripts/setup_eth3d.sh downloaded: every
/// image under each scene's images/ directory below the root
/// @param root The ETH3D directory, resources/datasets/ETH3D in a checkout
/// @return A provider named ETH3D, which provides nothing when the root or its
///         scenes are absent
inline std::shared_ptr<CVPerformanceDataProvider> makeEth3dProvider(const std::filesystem::path& root) {
  return std::make_shared<Eth3dProvider>(root);
}

}  // namespace lsfm::perf
