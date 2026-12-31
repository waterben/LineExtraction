//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************

#include <algorithm/ground_truth.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

using namespace lsfm;

namespace {

const std::string HEADER = "image_name,x1,y1,x2,y2\n";

/// The message of the refusal, or an empty string if the text is read.
std::string refusal(std::string_view text, const GroundTruthLimits& limits = {}) {
  try {
    GroundTruthLoader::parse(text, limits);
  } catch (const std::invalid_argument& error) {
    return error.what();
  }
  return {};
}

bool contains(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

void expect_segment(const LineSegment2d& segment, double x1, double y1, double x2, double y2) {
  EXPECT_NEAR(getX(segment.startPoint()), x1, 1e-9);
  EXPECT_NEAR(getY(segment.startPoint()), y1, 1e-9);
  EXPECT_NEAR(getX(segment.endPoint()), x2, 1e-9);
  EXPECT_NEAR(getY(segment.endPoint()), y2, 1e-9);
}

// =============================================================================
// What is read
// =============================================================================

TEST(GroundTruthParseTest, FiveFieldsWithHeaderAndCrlf) {
  // As Python's csv module writes it.
  const auto entries = GroundTruthLoader::parse(
      "image_name,x1,y1,x2,y2\r\nexample_lines.png,50.89,20.23,299.47,20.23\r\n"
      "example_lines.png,299.47,20.23,209.71,160.07\r\n");
  ASSERT_EQ(entries.size(), 1u);
  EXPECT_EQ(entries[0].image_name, "example_lines.png");
  ASSERT_EQ(entries[0].segments.size(), 2u);
  expect_segment(entries[0].segments[0], 50.89, 20.23, 299.47, 20.23);
  expect_segment(entries[0].segments[1], 299.47, 20.23, 209.71, 160.07);
}

TEST(GroundTruthParseTest, FiveFieldsWithoutHeaderKeepTheOrderOfTheImages) {
  const auto entries = GroundTruthLoader::parse("b.png,0,0,1,0\na b.png,0,0,2,0\nb.png,0,0,3,0");
  ASSERT_EQ(entries.size(), 2u);
  EXPECT_EQ(entries[0].image_name, "b.png");
  EXPECT_EQ(entries[0].segments.size(), 2u);
  EXPECT_EQ(entries[1].image_name, "a b.png");
  EXPECT_EQ(entries[1].segments.size(), 1u);
}

TEST(GroundTruthParseTest, FourFieldsAreOneImageWithoutAName) {
  const auto entries = GroundTruthLoader::parse("1.50,2,-3e1,4\n0,0,10,0\n");
  ASSERT_EQ(entries.size(), 1u);
  EXPECT_EQ(entries[0].image_name, "");
  ASSERT_EQ(entries[0].segments.size(), 2u);
  expect_segment(entries[0].segments[0], 1.5, 2, -30, 4);
}

TEST(GroundTruthParseTest, EmptyLinesAndAByteOrderMarkAreNoContent) {
  const auto entries = GroundTruthLoader::parse("\xef\xbb\xbf" + HEADER + "\n\xc3\xa4.png,0,0,1,0\r\n\r\n\n");
  ASSERT_EQ(entries.size(), 1u);
  EXPECT_EQ(entries[0].image_name, "\xc3\xa4.png");
}

TEST(GroundTruthParseTest, NothingToRead) {
  EXPECT_TRUE(GroundTruthLoader::parse("").empty());
  EXPECT_TRUE(GroundTruthLoader::parse(HEADER).empty());
}

// =============================================================================
// What is refused
// =============================================================================

TEST(GroundTruthParseTest, MalformedLinesAreRefusedWithTheirNumber) {
  const std::string bad[] = {
      "a.png,1,2,3",            // a missing field
      "a.png,1,2,3,4,5",        // a field too many
      "1,2,3,4",                // another format than the lines before
      "a.png,1,2,3,4x",         // a trailing character
      "a.png,1,2,3,4 ",         // a trailing space
      "a.png, 1,2,3,4",         // a leading space
      "a.png,+1,2,3,4",         // a plus sign
      "a.png,,2,3,4",           // an empty field
      "a.png,0x1,2,3,4",        // a hexadecimal number
      "a.png,nan,2,3,4",        // not a number
      "a.png,1,inf,3,4",        // not finite
      "a.png,1,2,1e400,4",      // too large for a double
      "a.png,1,2,3,1.1e7",      // beyond the largest coordinate
      "a.png,-1.1e7,2,3,4",     // beyond the smallest coordinate
      "\"a.png\",1,2,3,4",      // a quoted name
      "a.png,\"1\",2,3,4",      // a quoted number
      "a.png,5,6,5,6",          // no length
      ",1,2,3,4",               // no image name
      "a\t.png,1,2,3,4",        // a control character
      "a\xff.png,1,2,3,4",      // a name that is not UTF-8
      "a\xc3.png,1,2,3,4",      // a cut UTF-8 sequence
      "a\xc0\xaf.png,1,2,3,4",  // an overlong UTF-8 sequence
      "   ",                    // white space only
      "image_name,x1,y1,x2,y2"  // a second header
  };
  for (const auto& line : bad) {
    std::string text = HEADER;
    text.append("a.png,0,0,1,0\n").append(line).append("\n");
    const std::string message = refusal(text);
    EXPECT_TRUE(contains(message, "line 3")) << "'" << line << "': " << message;
  }
}

TEST(GroundTruthParseTest, ANulByteIsRefused) {
  using namespace std::string_literals;
  EXPECT_TRUE(contains(refusal("0,0,1,0\n0,0,\0001,0\n"s), "line 2"));
}

TEST(GroundTruthParseTest, TheFirstLineSetsTheFormat) {
  EXPECT_TRUE(contains(refusal("x1,y1,x2,y2\n0,0,1,0\n"), "line 1"));
  EXPECT_TRUE(contains(refusal("0,0,1\n"), "line 1"));
  EXPECT_TRUE(contains(refusal("0,0,1,0\na.png,0,0,1,0\n"), "line 2"));
  EXPECT_TRUE(contains(refusal(HEADER + "0,0,1,0\n"), "line 2"));
}

// =============================================================================
// Bounds
// =============================================================================

TEST(GroundTruthParseTest, DefaultLimits) {
  const GroundTruthLimits limits;
  EXPECT_EQ(limits.max_bytes, 32u * 1024 * 1024);
  EXPECT_EQ(limits.max_images, 100000u);
  EXPECT_EQ(limits.max_segments, 1000000u);
  EXPECT_EQ(limits.max_segments_per_image, 20000u);
  EXPECT_EQ(limits.max_line_bytes, 1024u);
  EXPECT_EQ(limits.max_name_bytes, 255u);
  EXPECT_DOUBLE_EQ(limits.max_coordinate, 1e7);
}

TEST(GroundTruthParseTest, BytesOfTheFile) {
  GroundTruthLimits limits;
  limits.max_bytes = 8;
  EXPECT_EQ(refusal("0,0,1,0\n", limits), "");
  EXPECT_TRUE(contains(refusal("0,0,1,0\n\n", limits), "8 bytes"));
}

TEST(GroundTruthParseTest, BytesOfALineAndOfAName) {
  GroundTruthLimits limits;
  limits.max_line_bytes = 12;
  EXPECT_EQ(refusal("0,0,1000,000\r\n", limits), "");
  EXPECT_TRUE(contains(refusal("0,0,1000,0000\n", limits), "line 1"));
  EXPECT_TRUE(contains(refusal("\n" + std::string(2000, '1') + "\n"), "line 2"));
  EXPECT_EQ(refusal(std::string(255, 'a') + ",0,0,1,0\n"), "");
  EXPECT_TRUE(contains(refusal(std::string(256, 'a') + ",0,0,1,0\n"), "255 bytes"));
}

TEST(GroundTruthParseTest, Coordinates) {
  EXPECT_EQ(refusal("-1e7,-1e7,1e7,1e7\n"), "");
  GroundTruthLimits limits;
  limits.max_coordinate = 100;
  EXPECT_TRUE(contains(refusal("0,0,101,0\n", limits), "line 1"));
}

TEST(GroundTruthParseTest, SegmentsOfTheFileAndOfAnImage) {
  GroundTruthLimits limits;
  limits.max_segments_per_image = 2;
  limits.max_segments = 3;
  const std::string three = "a,0,0,1,0\na,0,0,1,0\nb,0,0,1,0\n";
  EXPECT_EQ(refusal(three, limits), "");
  const std::string image = refusal("a,0,0,1,0\na,0,0,1,0\na,0,0,1,0\n", limits);
  EXPECT_TRUE(contains(image, "line 3") && contains(image, "2 segments")) << image;
  const std::string file = refusal(three + "b,0,0,1,0\n", limits);
  EXPECT_TRUE(contains(file, "line 4") && contains(file, "3 segments")) << file;
}

TEST(GroundTruthParseTest, Images) {
  GroundTruthLimits limits;
  limits.max_images = 2;
  EXPECT_EQ(refusal("a,0,0,1,0\nb,0,0,1,0\na,0,0,1,0\n", limits), "");
  const std::string message = refusal("a,0,0,1,0\nb,0,0,1,0\nc,0,0,1,0\n", limits);
  EXPECT_TRUE(contains(message, "line 3") && contains(message, "2 images")) << message;
}

// =============================================================================
// Normalized coordinates
// =============================================================================

TEST(GroundTruthParseTest, NormalizedCoordinatesAreScaledShiftedAndFlipped) {
  const NormalizedGroundTruth options;
  EXPECT_DOUBLE_EQ(options.image_width, 16384);
  EXPECT_DOUBLE_EQ(options.image_height, 16384);
  EXPECT_DOUBLE_EQ(options.reduced_scale, 16);
  EXPECT_DOUBLE_EQ(options.offset, 0.5);

  const auto entries = GroundTruthLoader::parse("0.25,0.125,0.5,0.125\n", options, 480);
  ASSERT_EQ(entries.size(), 1u);
  expect_segment(entries[0].segments.at(0), 255.96875, 351.96875, 511.96875, 351.96875);
}

TEST(GroundTruthParseTest, NormalizedRefusals) {
  const std::string text = "0.25,0.125,0.5,0.125\n";
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const NormalizedGroundTruth bad[] = {{16384, 16384, 0, 0.5},     {16384, 16384, -16, 0.5}, {16384, 16384, nan, 0.5},
                                       {0, 16384, 16, 0.5},        {16384, nan, 16, 0.5},    {16384, 16384, 16, nan},
                                       {16384, 16384, 1e-300, 0.5}};
  for (const auto& options : bad) {
    EXPECT_THROW(GroundTruthLoader::parse(text, options, 480), std::invalid_argument);
  }
  EXPECT_THROW(GroundTruthLoader::parse(text, NormalizedGroundTruth{}, 0), std::invalid_argument);
  // Pixel coordinates read as normalized ones leave the range.
  EXPECT_THROW(GroundTruthLoader::parse("0,0,20000,0\n", NormalizedGroundTruth{}, 480), std::invalid_argument);
}

}  // namespace
