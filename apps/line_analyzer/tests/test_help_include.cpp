/// @file test_help_include.cpp
/// @brief The help pages include the texts they share with the web Line Analyzer.

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <help_include.hpp>
#include <markdown_converter.hpp>
#include <sstream>
#include <string>
#include <vector>

namespace {

namespace fs = std::filesystem;

std::string read(const fs::path& path) {
  std::ifstream file(path);
  EXPECT_TRUE(file) << path;
  std::ostringstream text;
  text << file.rdbuf();
  return text.str();
}

std::vector<fs::path> pages() {
  const fs::path root = "apps/line_analyzer";
  std::vector<fs::path> found = {root / "README.md"};
  for (const auto& extension : fs::directory_iterator(root / "extensions")) {
    const fs::path page = extension.path() / "README.md";
    if (fs::exists(page)) found.push_back(page);
  }
  return found;
}

TEST(HelpInclude, TakesTheTextInPlaceOfItsLine) {
  const fs::path directory = fs::path(::testing::TempDir()) / "help_include";
  fs::create_directories(directory / "page");
  std::ofstream(directory / "shared.md") << "## Shared\n\n<!-- help:include other.md -->\n";

  const std::string expanded =
      lsfm::expandHelpIncludes("before\n<!-- help:include ../shared.md -->\nafter\n", directory / "page");

  EXPECT_EQ(expanded, "before\n## Shared\n\n<!-- help:include other.md -->\nafter\n");
}

TEST(HelpInclude, NamesAFileItCannotRead) {
  const std::string expanded = lsfm::expandHelpIncludes("<!-- help:include missing.md -->\n", ::testing::TempDir());

  EXPECT_NE(expanded.find("`missing.md` is not available"), std::string::npos);
}

TEST(HelpInclude, EveryPageFindsTheTextsItIncludes) {
  int including = 0;
  for (const fs::path& page : pages()) {
    const std::string source = read(page);
    const std::string expanded = lsfm::expandHelpIncludes(source, page.parent_path());

    EXPECT_EQ(expanded.find("<!-- help:include"), std::string::npos) << page;
    EXPECT_EQ(expanded.find("is not available"), std::string::npos) << page;
    if (source.find("<!-- help:include") != std::string::npos) ++including;
  }
  EXPECT_GT(including, 0);
}

TEST(HelpMarkdown, ABlankLineEndsATable) {
  const std::string html = lsfm::markdownToHtml("| a |\n|---|\n| 1 |\n\n| b |\n|---|\n| 2 |\n");

  EXPECT_NE(html.find("<th>b</th>"), std::string::npos) << html;
}

TEST(HelpInclude, TheLinkToASharedTextIsNotShown) {
  for (const fs::path& page : pages()) {
    const std::string html = lsfm::markdownToHtml(lsfm::expandHelpIncludes(read(page), page.parent_path()));

    EXPECT_EQ(html.find("Shared with the web Line Analyzer"), std::string::npos) << page;
  }
}

}  // namespace
