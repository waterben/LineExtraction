/// @file image_files.hpp
/// @brief Thesis evaluation: the images an evaluation runs on
///
/// Every evaluation takes a folder of images, or a single one, as its first argument.
/// Without an argument it runs on the first of its datasets that is there.

#pragma once

#include <utility/test_images.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

/// @brief The Middlebury images of the thesis, or else BSDS500 images, which Bazel downloads.
inline const std::vector<std::string> default_datasets = {"MDB/MiddEval3-Q", "BSDS500/val"};

/// @brief Find the images in a folder and its subfolders.
/// @param path Folder, or a single image.
/// @return The .jpg and .png files in alphabetical order.
inline std::vector<std::filesystem::path> findImages(const std::filesystem::path& path) {
  namespace fs = std::filesystem;
  std::vector<fs::path> files;
  auto add = [&files](const fs::path& file) {
    std::string ext = file.extension().generic_string();
    std::transform(ext.begin(), ext.end(), ext.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (fs::is_regular_file(file) && (ext == ".jpg" || ext == ".png")) files.push_back(file);
  };
  if (fs::is_directory(path)) {
    for (const auto& entry : fs::recursive_directory_iterator(path, fs::directory_options::follow_directory_symlink))
      add(entry.path());
  } else {
    add(path);
  }
  std::sort(files.begin(), files.end());
  return files;
}

/// @brief Find the images to evaluate and print where they are from.
/// @param argc Argument count from main().
/// @param argv Argument values from main(); the first is a folder or an image and replaces the datasets.
/// @param datasets Images or folders of them, as lsfm::TestImages::get() takes them, the preferred one first.
/// @return The images, or none after a message if there are none.
inline std::vector<std::filesystem::path> imagesToEvaluate(
    int argc, char** argv, const std::vector<std::string>& datasets = default_datasets) {
  lsfm::TestImages::init(argv[0]);
  std::string path;
  if (argc >= 2) {
    path = argv[1];
  } else {
    const auto dataset = std::find_if(datasets.begin(), datasets.end(), &lsfm::TestImages::has);
    if (dataset != datasets.end()) path = lsfm::TestImages::get(*dataset);
    if (dataset != datasets.begin() && datasets.front().rfind("MDB", 0) == 0) {
      std::cout << "The Middlebury images are not here; tools/scripts/setup_mdb_dataset.sh downloads them."
                << " Other images give other numbers than the thesis." << std::endl;
    }
  }

  const std::vector<std::filesystem::path> files = findImages(path);
  std::cout << "Found " << files.size() << " images in " << path << std::endl;
  return files;
}
