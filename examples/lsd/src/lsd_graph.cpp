/// @file lsd_graph.cpp
/// @brief Builds and draws the graph of an image's line segments.
///
/// Demonstrates the line segment graph:
/// - Building it from a detector's segments, support points and gradients
/// - Reading its nodes, their types and their uncertainty
/// - Exporting the validated junctions as point-on-line constraints
///
/// Segments are drawn green and possible occluders (the bars of T junctions)
/// orange. Each junction gets a circle colored by its type and the ellipse that
/// holds its position with 95 % probability, drawn four times as large.
///
/// @usage ./lsd_graph [image_path]
/// @param image_path Optional path to input image (default: windmill.jpg)

#include <lsd/line_graph.hpp>
#include <lsd/lsd_el.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <utility/show_image.hpp>
#include <utility/test_images.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <map>
#include <string>

namespace {

typedef float FT;

struct TypeStyle {
  std::string name;
  cv::Scalar color;
};

const TypeStyle& styleOf(lsfm::LineNodeType type) {
  static const std::map<lsfm::LineNodeType, TypeStyle> styles{
      {lsfm::LineNodeType::Endpoint, {"endpoint", {160, 160, 160}}},
      {lsfm::LineNodeType::Bend, {"bend", {200, 200, 0}}},
      {lsfm::LineNodeType::Corner, {"corner", {255, 0, 0}}},
      {lsfm::LineNodeType::L, {"L", {255, 0, 160}}},
      {lsfm::LineNodeType::T, {"T", {0, 0, 255}}},
      {lsfm::LineNodeType::Y, {"Y", {0, 200, 255}}},
      {lsfm::LineNodeType::X, {"X", {255, 0, 255}}},
      {lsfm::LineNodeType::Multi, {"multi", {0, 0, 0}}}};
  return styles.at(type);
}

cv::Point2f toPoint(const lsfm::Vec2<FT>& p) { return cv::Point2f(p[0], p[1]); }

/// The 95 % ellipse of a covariance (xx, xy, yy), enlarged to be visible.
cv::RotatedRect ellipseOf(const lsfm::Vec2<FT>& center, const std::array<FT, 3>& c) {
  constexpr FT kEnlarge = 4;
  const FT mean = (c[0] + c[2]) / 2, spread = std::hypot((c[0] - c[2]) / 2, c[1]);
  const FT scale = 2 * kEnlarge * std::sqrt(static_cast<FT>(5.991));
  const cv::Size2f size(scale * std::sqrt(mean + spread), scale * std::sqrt(std::max(mean - spread, FT(0))));
  const FT degrees = std::atan2(2 * c[1], c[0] - c[2]) * static_cast<FT>(90 / CV_PI);
  return cv::RotatedRect(toPoint(center), size, degrees);
}

}  // namespace

int main(int argc, char** argv) {
  lsfm::TestImages::init(argv[0]);
  const std::string filename = argc >= 2 ? argv[1] : lsfm::TestImages::windmill();
  cv::Mat src = cv::imread(filename, cv::IMREAD_GRAYSCALE);
  if (src.empty()) {
    std::cerr << "Cannot open " << filename << "\nUsage: ./lsd_graph [image_path]" << std::endl;
    return 1;
  }
  cv::GaussianBlur(src, src, cv::Size(3, 3), 0.6);

  lsfm::LsdEL<FT> detector;
  detector.detect(src);
  const lsfm::LineGraphBuilder<FT> builder;
  const int64 start = cv::getTickCount();
  const lsfm::LineGraph<FT> graph = builder.build(detector);
  const double milliseconds = 1000.0 * static_cast<double>(cv::getTickCount() - start) / cv::getTickFrequency();

  std::map<std::string, int> counts;
  for (const auto& node : graph.nodes()) ++counts[styleOf(node.type).name];
  std::cout << graph.edges().size() << " segments, " << graph.nodes().size() << " nodes in " << milliseconds << " ms\n";
  for (const auto& [name, count] : counts) std::cout << "  " << name << ": " << count << "\n";
  const lsfm::JunctionConstraints<FT> constraints = graph.constraints();
  std::cout << constraints.nodes.size() << " validated junctions constrain " << constraints.lines.size()
            << " line incidences" << std::endl;

  cv::Mat canvas;
  cv::cvtColor(src, canvas, cv::COLOR_GRAY2BGR);
  for (const auto& edge : graph.edges())
    cv::line(canvas, toPoint(graph.nodes()[edge.start].position), toPoint(graph.nodes()[edge.end].position),
             edge.occluder ? cv::Scalar(0, 140, 255) : cv::Scalar(0, 180, 0), 1, cv::LINE_AA);
  for (std::size_t j = 0; j != constraints.nodes.size(); ++j) {
    const cv::Scalar& color = styleOf(constraints.types[j]).color;
    cv::circle(canvas, toPoint(constraints.positions[j]), 3, color, 1, cv::LINE_AA);
    cv::ellipse(canvas, ellipseOf(constraints.positions[j], constraints.covariances[j]), color, 1, cv::LINE_AA);
  }
  lsfm::showImage("line graph", canvas);
  lsfm::waitForKey();
  return 0;
}
