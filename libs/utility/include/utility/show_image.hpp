//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file show_image.hpp
/// @brief Show images in windows, or save them where no window can open.
///
/// cv::imshow throws when OpenCV was built without a window system, the default here, or when there is no display.
/// The functions of this header then write each image to `results/<program>/<window>.png` instead, so that a program
/// gives its results everywhere.
///
/// Include this header only in applications, not in library code.
/// Link against //libs/utility:lib_utility_gui.

#pragma once

#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgcodecs/imgcodecs.hpp>
#include <utility/test_images.hpp>

#include <cctype>
#include <filesystem>
#include <iostream>
#include <string>

namespace lsfm {

/// @brief Check once per program if windows can be opened.
/// @param name Name of the window to try with, which stays open.
/// @return True if OpenCV can open windows.
inline bool hasWindows(const std::string& name) {
  static const bool available = [&name]() {
    try {
      cv::namedWindow(name);
      return true;
    } catch (const cv::Exception&) {
      return false;
    }
  }();
  return available;
}

/// @brief Convert an image to the 8 bit values that cv::imshow displays for it.
/// @param image Image of any depth; floating point values are expected between 0 and 1.
/// @return The image with 8 bit per channel.
inline cv::Mat displayedImage(const cv::Mat& image) {
  cv::Mat ret;
  switch (image.depth()) {
    case CV_32F:
    case CV_64F:
      image.convertTo(ret, CV_8U, 255);
      break;
    case CV_16U:
      image.convertTo(ret, CV_8U, 1. / 256);
      break;
    case CV_8S:
      image.convertTo(ret, CV_8U, 1, 128);
      break;
    case CV_16S:
      image.convertTo(ret, CV_8U, 1. / 256, 128);
      break;
    default:
      image.convertTo(ret, CV_8U);
  }
  return ret;
}

/// @brief File that showImage() writes for a window where no window can open.
/// @param name Window name; characters other than letters, digits, `-` and `.` become `_`.
/// @return Path relative to the working directory.
inline std::filesystem::path imageFile(const std::string& name) {
  std::string file;
  for (const char c : name) {
    const bool keep = std::isalnum(static_cast<unsigned char>(c)) != 0 || c == '-' || c == '.';
    if (keep || (!file.empty() && file.back() != '_')) file += keep ? c : '_';
  }
  while (!file.empty() && (file.back() == '_' || file.back() == '-')) file.pop_back();
  return std::filesystem::path("results") / TestImages::programName() / (file + ".png");
}

/// @brief Show an image in a window, or save it to imageFile() where no window can open.
/// @param name Window name.
/// @param image Image to show. A later image of the same name replaces it.
inline void showImage(const std::string& name, const cv::Mat& image) {
  if (hasWindows(name)) {
    cv::imshow(name, image);
    return;
  }
  const std::filesystem::path file = imageFile(name);
  static const bool announced = [&file]() {
    std::filesystem::create_directories(file.parent_path());
    std::cout << "No window can open here (on Linux, --config=gtk builds with windows). The images are saved to "
              << std::filesystem::absolute(file.parent_path()).string() << std::endl;
    return true;
  }();
  static_cast<void>(announced);
  if (!cv::imwrite(file.string(), displayedImage(image))) std::cerr << "Can not write " << file.string() << std::endl;
}

/// @brief Wait for a key in one of the windows of showImage().
/// @param delay Time to wait in ms; 0 waits until a key is pressed.
/// @return The key, or -1 if none was pressed in time. Without windows nobody can press a key: a call that would
///         wait forever returns 'q', the key that ends the programs, and any other returns -1, both at once.
inline int waitForKey(int delay = 0) {
  if (hasWindows("image")) return cv::waitKey(delay);
  return delay <= 0 ? 'q' : -1;
}

}  // namespace lsfm
