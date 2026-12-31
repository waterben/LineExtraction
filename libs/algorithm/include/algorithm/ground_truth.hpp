//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file ground_truth.hpp
/// @brief Ground truth line segment loading for benchmark datasets.
///
/// Reads ground truth annotations from CSV files and, strictly and within bounds,
/// from text of unknown origin.
/// Designed for datasets like Wireframe (ShanghaiTech) and York Urban DB.

#pragma once

#include <geometry/line.hpp>

#include <charconv>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

namespace lsfm {

/// @brief Ground truth entry for a single image.
struct GroundTruthEntry {
  std::string image_name{};                     ///< @brief Image filename.
  std::vector<LineSegment<double>> segments{};  ///< @brief Ground truth line segments.
};

/// @brief Bounds on the text GroundTruthLoader::parse reads.
struct GroundTruthLimits {
  std::size_t max_bytes{std::size_t{32} * 1024 * 1024};  ///< @brief Size of the text in bytes.
  std::size_t max_images{100000};                        ///< @brief Number of image names.
  std::size_t max_segments{1000000};                     ///< @brief Number of segments of all images.
  std::size_t max_segments_per_image{20000};             ///< @brief Number of segments of one image.
  std::size_t max_line_bytes{1024};                      ///< @brief Length of a line in bytes, without its end.
  std::size_t max_name_bytes{255};                       ///< @brief Length of an image name in bytes.
  double max_coordinate{1e7};                            ///< @brief Largest magnitude of a coordinate.
};

/// @brief How normalized ground truth coordinates map onto an image.
///
/// The coordinates are relative to a reduced copy of a large image, with the
/// origin at the lower left.
struct NormalizedGroundTruth {
  double image_width{16384};   ///< @brief Width of the large image in pixels.
  double image_height{16384};  ///< @brief Height of the large image in pixels.
  double reduced_scale{16};    ///< @brief Factor by which the large image was reduced, above 0.
  double offset{0.5};          ///< @brief Shift in pixels of the large image.

  /// @brief Map a point onto the reduced image.
  /// @param point Normalized point.
  /// @param rows Height of the reduced image in pixels, to flip the y axis.
  /// @return The point in image coordinates.
  cv::Point2d to_image(const cv::Point2d& point, int rows) const {
    return cv::Point2d(((image_width * point.x) / reduced_scale) - offset / reduced_scale,
                       rows - ((image_height * point.y) / reduced_scale) - offset / reduced_scale);
  }
};

/// @brief Load ground truth line segments from CSV files.
///
/// CSV format: one line per segment, with columns:
/// `image_name,x1,y1,x2,y2`
///
/// Groups segments by image name into GroundTruthEntry objects.
///
/// load_csv reads a file of a trusted source and skips what it cannot read. parse
/// reads text of unknown origin and refuses all of it at the first fault.
class GroundTruthLoader {
 public:
  /// @brief Read ground truth text strictly and within bounds.
  ///
  /// The lines are `image_name,x1,y1,x2,y2`, with that header or none, or
  /// `x1,y1,x2,y2` without a header. The first line sets which of the two. Lines
  /// end with LF or CRLF; empty lines and a UTF-8 byte order mark are skipped.
  /// Numbers are decimal, with no white space, plus sign or quote around them.
  /// @param text The whole file.
  /// @param limits Bounds the text has to keep.
  /// @return One entry per image name, in the order of first appearance. Text
  /// without names gives one entry with an empty name; text without segments none.
  /// @throws std::invalid_argument With the line number, if a line is malformed,
  /// holds a number that is not finite or out of range or a segment without
  /// length, or if a bound is passed.
  static std::vector<GroundTruthEntry> parse(std::string_view text, const GroundTruthLimits& limits = {}) {
    return parse_text(text, limits, nullptr, 0);
  }

  /// @brief Read normalized ground truth text and map it onto an image.
  /// @param text The whole file, as for the other overload.
  /// @param normalized How the coordinates map onto the image.
  /// @param rows Height of the image in pixels, above 0.
  /// @param limits Bounds the text has to keep, also for the mapped coordinates.
  /// @return The entries in image coordinates.
  /// @throws std::invalid_argument As the other overload, and if a value of the
  /// mapping is not finite or a size, scale or height is not above 0.
  static std::vector<GroundTruthEntry> parse(std::string_view text,
                                             const NormalizedGroundTruth& normalized,
                                             int rows,
                                             const GroundTruthLimits& limits = {}) {
    if (!(std::isfinite(normalized.image_width) && normalized.image_width > 0 &&
          std::isfinite(normalized.image_height) && normalized.image_height > 0 &&
          std::isfinite(normalized.reduced_scale) && normalized.reduced_scale > 0 && std::isfinite(normalized.offset) &&
          rows > 0)) {
      throw std::invalid_argument(
          "ground truth: image width, image height, reduced scale and rows must be above 0, the offset finite");
    }
    return parse_text(text, limits, &normalized, rows);
  }

  /// @brief Load ground truth from a CSV file.
  /// @param csv_path Path to the CSV file.
  /// @return One entry per run of consecutive lines with the same image name; rows without a name are dropped.
  /// @note The first line is taken for a header, and skipped, if it contains "image" or "x1" anywhere.
  /// @throws std::runtime_error if file cannot be opened.
  static std::vector<GroundTruthEntry> load_csv(const std::string& csv_path) {
    std::ifstream file(csv_path);
    if (!file.is_open()) {
      throw std::runtime_error("Cannot open ground truth file: " + csv_path);
    }

    std::vector<GroundTruthEntry> result;
    std::string line;
    std::string current_image;
    GroundTruthEntry current_entry;

    // Skip header if present
    if (std::getline(file, line)) {
      if (line.find("image") != std::string::npos || line.find("x1") != std::string::npos) {
        // Header line, skip
      } else {
        // Not a header, parse it
        parse_line(line, current_image, current_entry, result);
      }
    }

    while (std::getline(file, line)) {
      parse_line(line, current_image, current_entry, result);
    }

    // Push last entry
    if (!current_entry.image_name.empty()) {
      result.push_back(std::move(current_entry));
    }

    return result;
  }

  /// @brief Create a ground truth entry from individual line segments.
  /// @param image_name Name of the image.
  /// @param segments Ground truth line segments.
  /// @return GroundTruthEntry.
  static GroundTruthEntry make_entry(const std::string& image_name, const std::vector<LineSegment<double>>& segments) {
    GroundTruthEntry entry;
    entry.image_name = image_name;
    entry.segments = segments;
    return entry;
  }

  /// @brief Save ground truth entries to a CSV file.
  /// @param csv_path Output CSV file path.
  /// @param entries Ground truth entries to save.
  /// @throws std::runtime_error if file cannot be opened.
  static void save_csv(const std::string& csv_path, const std::vector<GroundTruthEntry>& entries) {
    std::ofstream file(csv_path);
    if (!file.is_open()) {
      throw std::runtime_error("Cannot open output file: " + csv_path);
    }

    file << "image_name,x1,y1,x2,y2\n";
    for (const auto& entry : entries) {
      for (const auto& seg : entry.segments) {
        auto sp = seg.startPoint();
        auto ep = seg.endPoint();
        file << entry.image_name << "," << getX(sp) << "," << getY(sp) << "," << getX(ep) << "," << getY(ep) << "\n";
      }
    }
  }

 private:
  /// @brief Refuse the text for what a line holds.
  /// @param line Number of the line, from 1.
  /// @param reason What is wrong with it.
  /// @throws std::invalid_argument Always.
  [[noreturn]] static void refuse(std::size_t line, const std::string& reason) {
    throw std::invalid_argument("ground truth, line " + std::to_string(line) + ": " + reason);
  }

  /// @brief Whether a string is well-formed UTF-8.
  /// @param text Bytes to check.
  /// @return True if every sequence is complete, shortest and names a code point.
  static bool is_utf8(std::string_view text) {
    for (std::size_t i = 0; i < text.size();) {
      const auto lead = static_cast<unsigned char>(text[i]);
      std::size_t length = 1;
      unsigned int code = lead, smallest = 0;
      if (lead >= 0x80) {
        if ((lead & 0xE0) == 0xC0) {
          length = 2, code = lead & 0x1Fu, smallest = 0x80;
        } else if ((lead & 0xF0) == 0xE0) {
          length = 3, code = lead & 0x0Fu, smallest = 0x800;
        } else if ((lead & 0xF8) == 0xF0) {
          length = 4, code = lead & 0x07u, smallest = 0x10000;
        } else {
          return false;
        }
      }
      if (length > text.size() - i) return false;
      for (std::size_t k = 1; k < length; ++k) {
        const auto next = static_cast<unsigned char>(text[i + k]);
        if ((next & 0xC0) != 0x80) return false;
        code = (code << 6) | (next & 0x3Fu);
      }
      if (code < smallest || code > 0x10FFFF || (code >= 0xD800 && code <= 0xDFFF)) return false;
      i += length;
    }
    return true;
  }

  /// @brief Read a field that has to be one finite number within the limit.
  /// @param field The whole field.
  /// @param line Number of its line, for the refusal.
  /// @param limits Bounds of the text.
  /// @return The number.
  static double number(std::string_view field, std::size_t line, const GroundTruthLimits& limits) {
    double value = 0;
    const char* first = field.data();
    const char* last = first + field.size();
    const auto [end, error] = std::from_chars(first, last, value);
    if (error == std::errc::result_out_of_range) refuse(line, "a number is out of range");
    if (error != std::errc() || end != last) refuse(line, "a field is not a number");
    if (!std::isfinite(value)) refuse(line, "a number is not finite");
    if (std::abs(value) > limits.max_coordinate) refuse(line, "a coordinate is out of range");
    return value;
  }

  /// @brief Read the whole text.
  /// @param text The whole file.
  /// @param limits Bounds the text has to keep.
  /// @param normalized Mapping onto the image, null for image coordinates.
  /// @param rows Height of the image, used with a mapping.
  /// @return One entry per image name.
  static std::vector<GroundTruthEntry> parse_text(std::string_view text,
                                                  const GroundTruthLimits& limits,
                                                  const NormalizedGroundTruth* normalized,
                                                  int rows) {
    if (text.size() > limits.max_bytes) {
      throw std::invalid_argument("ground truth: the file is larger than " + std::to_string(limits.max_bytes) +
                                  " bytes");
    }
    if (text.substr(0, 3) == "\xEF\xBB\xBF") text.remove_prefix(3);

    std::vector<GroundTruthEntry> result;
    std::map<std::string_view, std::size_t> images;
    std::size_t segments = 0, number_of_line = 0, fields_per_line = 0;
    while (!text.empty()) {
      ++number_of_line;
      const std::size_t end = text.find('\n');
      std::string_view line = text.substr(0, end);
      text.remove_prefix(end == std::string_view::npos ? text.size() : end + 1);
      if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
      if (line.empty()) continue;

      if (line.size() > limits.max_line_bytes) {
        refuse(number_of_line, "longer than " + std::to_string(limits.max_line_bytes) + " bytes");
      }
      for (const char c : line) {
        if (static_cast<unsigned char>(c) < 0x20 || c == 0x7F) refuse(number_of_line, "a control character");
        if (c == '"') refuse(number_of_line, "a quote");
      }
      if (fields_per_line == 0 && line == "image_name,x1,y1,x2,y2") {
        fields_per_line = 5;
        continue;
      }

      std::string_view fields[5];
      std::size_t count = 0;
      for (std::string_view rest = line;;) {
        const std::size_t comma = rest.find(',');
        if (count < 5) fields[count] = rest.substr(0, comma);
        ++count;
        if (comma == std::string_view::npos) break;
        rest.remove_prefix(comma + 1);
      }
      if (fields_per_line == 0 && (count == 4 || count == 5)) fields_per_line = count;
      if (fields_per_line == 0) refuse(number_of_line, "4 or 5 fields expected");
      if (count != fields_per_line) refuse(number_of_line, std::to_string(fields_per_line) + " fields expected");

      const std::size_t first = fields_per_line - 4;
      const std::string_view name = first == 1 ? fields[0] : std::string_view();
      if (first == 1) {
        if (name.empty()) refuse(number_of_line, "no image name");
        if (name.size() > limits.max_name_bytes) {
          refuse(number_of_line, "an image name longer than " + std::to_string(limits.max_name_bytes) + " bytes");
        }
        if (!is_utf8(name)) refuse(number_of_line, "an image name that is not UTF-8");
      }

      cv::Point2d start(number(fields[first], number_of_line, limits),
                        number(fields[first + 1], number_of_line, limits));
      cv::Point2d stop(number(fields[first + 2], number_of_line, limits),
                       number(fields[first + 3], number_of_line, limits));
      if (normalized) {
        start = normalized->to_image(start, rows);
        stop = normalized->to_image(stop, rows);
        for (const double value : {start.x, start.y, stop.x, stop.y}) {
          if (!(std::abs(value) <= limits.max_coordinate)) refuse(number_of_line, "a coordinate is out of range");
        }
      }
      if (std::hypot(stop.x - start.x, stop.y - start.y) < std::numeric_limits<double>::epsilon()) {
        refuse(number_of_line, "a segment without length");
      }

      auto image = images.find(name);
      if (image == images.end()) {
        if (result.size() >= limits.max_images) {
          refuse(number_of_line, "more than " + std::to_string(limits.max_images) + " images");
        }
        image = images.emplace(name, result.size()).first;
        result.push_back({std::string(name), {}});
      }
      auto& entry = result[image->second];
      if (segments >= limits.max_segments) {
        refuse(number_of_line, "more than " + std::to_string(limits.max_segments) + " segments");
      }
      if (entry.segments.size() >= limits.max_segments_per_image) {
        refuse(number_of_line, "more than " + std::to_string(limits.max_segments_per_image) + " segments in one image");
      }
      entry.segments.emplace_back(start, stop);
      ++segments;
    }
    return result;
  }

  /// @brief Parse a single CSV line.
  ///
  /// An empty line and a line whose coordinates cannot be read are skipped.
  /// @param line The line, `image_name,x1,y1,x2,y2`.
  /// @param current_image Name of the image of the previous line, updated.
  /// @param current_entry Entry being collected, receives the segment.
  /// @param result Receives current_entry when the image name changes.
  static void parse_line(const std::string& line,
                         std::string& current_image,
                         GroundTruthEntry& current_entry,
                         std::vector<GroundTruthEntry>& result) {
    if (line.empty()) return;

    std::istringstream ss(line);
    std::string image_name;
    double x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    char delim = 0;

    std::getline(ss, image_name, ',');
    ss >> x1 >> delim >> y1 >> delim >> x2 >> delim >> y2;

    if (ss.fail()) return;

    if (image_name != current_image) {
      if (!current_entry.image_name.empty()) {
        result.push_back(std::move(current_entry));
        current_entry = GroundTruthEntry();
      }
      current_image = image_name;
      current_entry.image_name = image_name;
    }

    current_entry.segments.emplace_back(cv::Point2d(x1, y1), cv::Point2d(x2, y2));
  }
};

}  // namespace lsfm
