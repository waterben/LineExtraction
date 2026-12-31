/// @file help_include.hpp
/// @brief The shared help texts a help page includes.

#pragma once

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace lsfm {

/// @brief Put the included texts in the places of their include lines.
///
/// A line `<!-- help:include path -->` stands for the Markdown file at `path`.
/// The web Line Analyzer reads the same line in its guides. An included text
/// is taken as it is: its own include lines are not followed.
///
/// @param markdown  The source of a help page.
/// @param directory The directory of the page, which the paths start at.
/// @return The source with every include line replaced, by a note that names the
///         file where it cannot be read.
inline std::string expandHelpIncludes(const std::string& markdown, const std::filesystem::path& directory) {
  const std::string open = "<!-- help:include ";
  const std::string close = " -->";
  std::istringstream lines(markdown);
  std::ostringstream out;
  std::string line;
  while (std::getline(lines, line)) {
    if (line.size() <= open.size() + close.size() || line.compare(0, open.size(), open) != 0 ||
        line.compare(line.size() - close.size(), close.size(), close) != 0) {
      out << line << '\n';
      continue;
    }
    const std::string path = line.substr(open.size(), line.size() - open.size() - close.size());
    std::ifstream file(directory / path);
    if (file) {
      std::string included;
      while (std::getline(file, included)) out << included << '\n';
    } else {
      out << "The shared help text `" << path << "` is not available.\n";
    }
  }
  return out.str();
}

}  // namespace lsfm
