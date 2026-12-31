//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_images.hpp
/// @brief Utility for resolving test image paths under Bazel and in standalone runs.
///
/// This header provides a simple way to locate test images in examples and tests.
/// It supports Bazel runs (via runfiles) and standalone runs (relative paths).
///
/// @code
/// #include <utility/test_images.hpp>
///
/// int main(int argc, char** argv) {
///     // Initialize once at program start
///     lsfm::TestImages::init(argv[0]);
///
///     // Get path to a test image
///     std::string path = lsfm::TestImages::get("windmill.jpg");
///     cv::Mat img = cv::imread(path);
///
///     // For stereo images
///     std::string left = lsfm::TestImages::stereoPair("Adirondack").first;
///     std::string right = lsfm::TestImages::stereoPair("Adirondack").second;
/// }
/// @endcode

#pragma once

#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace lsfm {

/// @brief Utility class for resolving test image paths.
///
/// Searches for images in standard locations:
/// - Bazel: via runfiles (`@bsds500`, `//resources`, `//resources/datasets`)
/// - Standalone: resources/datasets/, ../resources/datasets/, etc.
///
/// Supported datasets: windmill, BSDS500, MDB stereo, noise,
/// York Urban, Wireframe.
class TestImages {
 public:
  /// @brief Initialize the test image resolver.
  /// @param argv0 The argv[0] from main() - used for runfiles detection
  /// Call this once at program start before using get().
  ///
  /// `bazel run` starts a program inside its runfiles. init() then changes to the directory the command was
  /// called from, so that a relative path on the command line, or of a result, is relative to that directory.
  static void init(const char* argv0) {
    instance().argv0_ = argv0 ? argv0 : "";
    instance().initialized_ = true;
    instance().detectSearchPaths();
    if (const char* caller_dir = std::getenv("BUILD_WORKING_DIRECTORY")) {
      std::error_code ec;
      std::filesystem::current_path(caller_dir, ec);
      if (ec) std::cerr << "Warning: Can not change to " << caller_dir << ": " << ec.message() << std::endl;
    }
  }

  /// @brief Name of the running program, taken from the argv[0] given to init().
  /// @return The file name without its extension, or "program" without an argv[0].
  static std::string programName() {
    const std::string name = std::filesystem::path(instance().argv0_).stem().string();
    return name.empty() ? "program" : name;
  }

  /// @brief Get the full path to a test image.
  /// @param relative_path The relative path within datasets (e.g., "windmill.jpg", "noise/bike.png")
  /// @return The resolved absolute path, or @p relative_path unchanged, with a warning on stderr, if not found
  static std::string get(const std::string& relative_path) {
    if (!instance().initialized_) {
      std::cerr << "Warning: TestImages::init() not called, using default paths" << std::endl;
      instance().detectSearchPaths();
      instance().initialized_ = true;
    }
    return instance().resolve(relative_path);
  }

  /// @brief Check if a test image or a folder of them is there.
  /// @param relative_path The relative path within datasets (e.g., "MDB/MiddEval3-Q")
  /// @return True if it is found in one of the search locations. These are set up by init() or the first get();
  ///         before that the result is false.
  static bool has(const std::string& relative_path) { return !instance().find(relative_path).empty(); }

  /// @brief Get path to the windmill test image (convenience).
  ///
  /// @return Path of the image, as get() returns it.
  static std::string windmill() { return get("windmill.jpg"); }

  /// @brief Get path to the image of a bright disk on a dark background (convenience).
  /// @return Path of the image.
  static std::string circle() { return get("circle.png"); }

  /// @brief Get path to an image in the noise dataset.
  /// @param name Image name (e.g., "bike.png", "circle.png")
  /// @return Path of the image, as get() returns it.
  static std::string noise(const std::string& name) { return get("noise/" + name); }

  /// @brief Get path to a BSDS500 image.
  /// @param name Image name (e.g., "100007.jpg")
  /// @param split Dataset split: "train", "test", "val", or empty for flat structure
  /// @return Path of the image, as get() returns it.
  static std::string bsds500(const std::string& name, const std::string& split = "") {
    if (!split.empty()) {
      return get("BSDS500/" + split + "/" + name);
    }
    return get("BSDS500/" + name);
  }

  /// @brief Get path to a York Urban Line Segment Database image.
  /// @param name Image name (e.g., "P1010001.jpg")
  /// @return Path of the image, as get() returns it.
  /// @note Dataset must be downloaded using ./tools/scripts/setup_york_urban.sh
  static std::string yorkUrban(const std::string& name) { return get("YorkUrban/images/" + name); }

  /// @brief Get path to a Wireframe dataset image.
  /// @param name Image name (e.g., "00031546.jpg")
  /// @return Path of the image, as get() returns it.
  /// @note Dataset must be downloaded using ./tools/scripts/setup_wireframe.sh
  static std::string wireframe(const std::string& name) { return get("Wireframe/images/" + name); }

  /// @brief Get path to a ground truth CSV file.
  /// @param name CSV name (e.g., "york_urban_gt.csv" or "wireframe_gt.csv")
  /// @return Path of the file, as get() returns it.
  /// @note Generated by the dataset setup scripts
  static std::string groundTruthCsv(const std::string& name) { return get("ground_truth/" + name); }

  /// @brief Get path to a MDB stereo pair (left/right images).
  /// @param scene Scene name (e.g., "Adirondack", "Bicycle1")
  /// @param resolution Resolution: "Q" (quarter), "H" (half), or "F" (full)
  /// @return Pair of paths (left, right), each as get() returns it: the relative path if the file is not found
  /// @note Dataset must be downloaded using ./tools/scripts/setup_mdb_dataset.sh
  static std::pair<std::string, std::string> stereoPair(const std::string& scene, const std::string& resolution = "H") {
    std::string res_dir = "MDB/MiddEval3-" + resolution;
    std::string left = get(res_dir + "/" + scene + "/im0.png");
    std::string right = get(res_dir + "/" + scene + "/im1.png");
    return {left, right};
  }

  /// @brief Get the left image of a MDB stereo pair.
  /// @param scene Scene name (e.g., "Adirondack")
  /// @param resolution Resolution: "Q", "H", or "F"
  /// @return Path of the image, as get() returns it.
  static std::string stereoLeft(const std::string& scene, const std::string& resolution = "H") {
    return stereoPair(scene, resolution).first;
  }

  /// @brief Get the right image of a MDB stereo pair.
  /// @param scene Scene name (e.g., "Adirondack")
  /// @param resolution Resolution: "Q", "H", or "F"
  /// @return Path of the image, as get() returns it.
  static std::string stereoRight(const std::string& scene, const std::string& resolution = "H") {
    return stereoPair(scene, resolution).second;
  }

  /// @brief Check if running under Bazel.
  ///
  /// @return True if the environment variable RUNFILES_DIR or RUNFILES_MANIFEST_FILE is set.
  static bool isBazelRun() {
    // Check for Bazel runfiles environment variables
    return std::getenv("RUNFILES_DIR") != nullptr || std::getenv("RUNFILES_MANIFEST_FILE") != nullptr;
  }

 private:
  TestImages() : argv0_{}, search_paths_{}, bsds500_paths_{}, initialized_{false} {}
  static TestImages& instance() {
    static TestImages inst;
    return inst;
  }

  void detectSearchPaths() {
    namespace fs = std::filesystem;
    search_paths_.clear();

    bsds500_paths_.clear();

    // Bazel: `bazel test` names the runfiles, `bazel run` only starts the program in them. They always lie beside
    // the program, so a direct call of the binary finds them there too.
    std::vector<fs::path> runfiles_dirs;
    if (const char* runfiles_dir = std::getenv("RUNFILES_DIR")) runfiles_dirs.emplace_back(runfiles_dir);
    if (!argv0_.empty()) runfiles_dirs.emplace_back(argv0_ + ".runfiles");
    for (const auto& dir : runfiles_dirs) {
      std::error_code ec;
      if (dir.empty() || !fs::is_directory(dir, ec)) continue;
      const fs::path runfiles = fs::absolute(dir);
      // Images (windmill.jpg, etc.) and downloaded datasets (noise, MDB, etc.) of this repository
      search_paths_.push_back((runfiles / "_main" / "resources").string());
      search_paths_.push_back((runfiles / "_main" / "resources" / "datasets").string());
      // The BSDS500 repository, whose directory name is the canonical one Bazel gives it
      for (const auto& repository : fs::directory_iterator(runfiles, ec)) {
        const fs::path images = repository.path() / "BSDS500" / "data" / "images";
        if (fs::is_directory(images, ec)) bsds500_paths_.push_back(images);
      }
    }

    // Standalone: search relative to working directory and executable
    std::vector<std::string> relative_paths = {
        "resources",       "resources/datasets",       "../resources",       "../resources/datasets",
        "../../resources", "../../resources/datasets", "../../../resources", "../../../resources/datasets",
    };

    for (const auto& rel : relative_paths) {
      if (fs::exists(rel)) {
        search_paths_.push_back(fs::absolute(rel).string());
      }
    }

    // Also try from executable directory if argv0 is available
    if (!argv0_.empty()) {
      fs::path exe_dir = fs::path(argv0_).parent_path();
      if (!exe_dir.empty()) {
        for (const auto& rel : relative_paths) {
          fs::path candidate = exe_dir / rel;
          if (fs::exists(candidate)) {
            search_paths_.push_back(fs::absolute(candidate).string());
          }
        }
      }
    }
  }

  std::string find(const std::string& relative_path) const {
    namespace fs = std::filesystem;

    for (const auto& base : search_paths_) {
      fs::path full_path = fs::path(base) / relative_path;
      if (fs::exists(full_path)) {
        return full_path.string();
      }
    }

    const fs::path in_bsds500 = fs::path(relative_path).lexically_relative("BSDS500");
    if (!in_bsds500.empty() && *in_bsds500.begin() != "..") {
      for (const auto& images : bsds500_paths_) {
        fs::path full_path = images / in_bsds500;
        if (fs::exists(full_path)) return full_path.lexically_normal().string();
      }
    }
    return {};
  }

  std::string resolve(const std::string& relative_path) const {
    std::string found = find(relative_path);
    if (!found.empty()) return found;

    // Not found - return the relative path as fallback (may work if cwd is correct)
    std::cerr << "Warning: Test image not found: " << relative_path << std::endl;
    std::cerr << "  Searched in:" << std::endl;
    for (const auto& p : search_paths_) {
      std::cerr << "    - " << p << std::endl;
    }
    return relative_path;
  }

  std::string argv0_;
  std::vector<std::string> search_paths_;
  std::vector<std::filesystem::path> bsds500_paths_;
  bool initialized_;
};

}  // namespace lsfm
