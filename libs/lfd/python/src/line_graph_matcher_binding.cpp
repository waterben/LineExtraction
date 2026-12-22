/// @file line_graph_matcher_binding.cpp
/// @brief pybind11 bindings of the line graph descriptor and matcher.

#include "line_graph_matcher_binding.hpp"

#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lfd/LineGraphMatcher.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace py = pybind11;

namespace lsfm {
namespace python {

namespace {

/// Copies a 2-D float array with one row per segment into a CV_32F matrix, empty for None.
cv::Mat appearanceRows(const std::optional<py::array>& appearance, std::size_t segments) {
  if (!appearance) return {};
  if (appearance->ndim() != 2 || appearance->dtype().kind() != 'f')
    throw std::invalid_argument("line graph matcher: appearance must be a 2-D float array or None");
  // An array without rows would pass for no appearance at all.
  if (static_cast<std::size_t>(appearance->shape(0)) != segments)
    throw std::invalid_argument("line graph matcher: " + std::to_string(segments) + " segments, but " +
                                std::to_string(appearance->shape(0)) + " appearance rows");
  // A contiguous float32 copy, or the array itself when it already is one.
  const py::array_t<float, py::array::c_style | py::array::forcecast> values(*appearance);
  const auto in = values.unchecked<2>();
  cv::Mat ret(static_cast<int>(in.shape(0)), static_cast<int>(in.shape(1)), CV_32F);
  for (int r = 0; r != ret.rows; ++r)
    for (int c = 0; c != ret.cols; ++c) ret.at<float>(r, c) = in(r, c);
  return ret;
}

/// The index pairs of matches as a new (N, 2) array.
template <class FT>
py::array_t<std::int64_t> indexPairs(const std::vector<DescriptorMatch<FT>>& matches) {
  py::array_t<std::int64_t> ret({static_cast<py::ssize_t>(matches.size()), py::ssize_t{2}});
  auto out = ret.template mutable_unchecked<2>();
  py::ssize_t i = 0;
  for (const DescriptorMatch<FT>& match : matches) {
    out(i, 0) = match.queryIdx;
    out(i, 1) = match.matchIdx;
    ++i;
  }
  return ret;
}

/// The distances of matches as a new (N,) array.
template <class FT>
py::array_t<FT> distances(const std::vector<DescriptorMatch<FT>>& matches) {
  py::array_t<FT> ret(static_cast<py::ssize_t>(matches.size()));
  auto out = ret.template mutable_unchecked<1>();
  py::ssize_t i = 0;
  for (const DescriptorMatch<FT>& match : matches) out(i++) = match.distance;
  return ret;
}

template <class FT>
void bindDescriptor(py::module_& m, const std::string& suffix) {
  using Options = LineGraphDescriptorOptions<FT>;
  py::class_<Options>(m, ("LineGraphDescriptorOptions" + suffix).c_str(),
                      "Settings of LineGraphDescriptor; lengths are in pixels.")
      .def(py::init<>(), "Create the default settings.")
      .def_readwrite("radius", &Options::radius, "Distance between midpoints below which a segment is a neighbor.")
      .def_readwrite("rings", &Options::rings, "Number of distance rings, each reaching twice as far as the last.")
      .def_readwrite("position_bins", &Options::position_bins,
                     "Number of bins of the direction in which a neighbor lies.")
      .def_readwrite("direction_bins", &Options::direction_bins, "Number of bins of the direction of a neighbor.")
      .def_readwrite("min_length", &Options::min_length, "Shortest segment that counts as a neighbor.");

  using Descriptor = LineGraphDescriptor<FT>;
  py::class_<Descriptor>(m, ("LineGraphDescriptor" + suffix).c_str(),
                         "Describes each segment of a line graph by the segments around it.")
      .def(py::init<const Options&>(), py::arg("options") = Options(),
           "Create a descriptor; raises ValueError for settings out of range.")
      .def("size", &Descriptor::size, "Number of elements of one descriptor.")
      .def(
          "compute",
          [](const Descriptor& self, const typename Descriptor::SegmentVector& segments, const LineGraph<FT>& graph) {
            const cv::Mat rows = self.compute(segments, graph);
            py::array_t<float> ret({static_cast<py::ssize_t>(rows.rows), static_cast<py::ssize_t>(rows.cols)});
            auto out = ret.mutable_unchecked<2>();
            for (int r = 0; r != rows.rows; ++r)
              for (int c = 0; c != rows.cols; ++c) out(r, c) = rows.at<float>(r, c);
            return ret;
          },
          py::arg("segments"), py::arg("graph"),
          "Describe every segment, as a new (N, size()) float32 array.\n\n"
          "The graph must be that of these segments.");
}

template <class FT>
void bindOptions(py::module_& m, const std::string& suffix) {
  using Options = LineGraphMatcherOptions<FT>;
  py::class_<Options>(m, ("LineGraphMatcherOptions" + suffix).c_str(),
                      "Settings of LineGraphMatcher; lengths are in pixels.")
      .def(py::init<>(), "Create the default settings.")
      .def_readwrite("min_length", &Options::min_length, "Shortest segment that is matched.")
      .def_readwrite("candidates", &Options::candidates,
                     "Number of nearest segments of the other image each segment may be matched to.")
      .def_readwrite("neighbors", &Options::neighbors,
                     "Number of nearest segments of the same image that may support a match.")
      .def_readwrite("context_weight", &Options::context_weight,
                     "Weight of the graph descriptor's distance beside the appearance distance.")
      .def_readwrite("temperature", &Options::temperature,
                     "How much a candidate loses for being farther than the best one of either segment.")
      .def_readwrite("distance_scale", &Options::distance_scale,
                     "Scale over which a large distance lowers a candidate.")
      .def_readwrite("angle_std", &Options::angle_std,
                     "Tolerated difference between the turns of a segment and of its neighbor, in degrees.")
      .def_readwrite("offset_std", &Options::offset_std,
                     "Tolerated difference of a neighbor's offset, as a fraction of its distance.")
      .def_readwrite("offset_slack", &Options::offset_slack, "Added to a neighbor's distance.")
      .def_readwrite("isolated_support", &Options::isolated_support,
                     "Support every candidate has without any neighbor.")
      .def_readwrite("iterations", &Options::iterations,
                     "Number of rounds in which the neighbors' matches are taken into account.")
      .def_readwrite("min_common", &Options::min_common,
                     "Least number of matched segments two matched junctions share.")
      .def_readwrite("context", &Options::context, "Settings of the graph descriptor.");
}

template <class FT>
void bindMatcher(py::module_& m, const std::string& suffix) {
  using Matches = LineGraphMatches<FT>;
  py::class_<Matches>(m, ("LineGraphMatches" + suffix).c_str(),
                      "The segments and junctions two images have in common, by ascending distance.\n\n"
                      "Every property returns a new array.")
      .def_property_readonly(
          "lines", [](const Matches& self) { return indexPairs(self.lines); },
          "(N, 2) indices of matched segments in segments_a and segments_b.")
      .def_property_readonly(
          "line_distances", [](const Matches& self) { return distances(self.lines); },
          "(N,) distance of each line match, at least 0; smaller is better.")
      .def_property_readonly(
          "nodes", [](const Matches& self) { return indexPairs(self.nodes); },
          "(M, 2) indices of matched junctions among the nodes of graph_a and graph_b.")
      .def_property_readonly(
          "node_distances", [](const Matches& self) { return distances(self.nodes); },
          "(M,) mean distance of the line matches two junctions share.");

  using Matcher = LineGraphMatcher<FT>;
  using View = typename Matcher::View;
  const py::class_<View> view(m, ("LineGraphView" + suffix).c_str(),
                              "What a LineGraphMatcher needs to know of one image, as its prepare returns it.\n\n"
                              "It holds copies only and can take part in any number of matches.");

  py::class_<Matcher>(m, ("LineGraphMatcher" + suffix).c_str(),
                      "Matches the segments of two line graphs by their appearance and their neighbors.")
      .def(py::init<const LineGraphMatcherOptions<FT>&>(), py::arg("options") = LineGraphMatcherOptions<FT>(),
           "Create a matcher; raises ValueError for settings out of range.")
      .def(
          "match",
          [](const Matcher& self, const typename Matcher::SegmentVector& segments_a, const LineGraph<FT>& graph_a,
             const std::optional<py::array>& appearance_a, const typename Matcher::SegmentVector& segments_b,
             const LineGraph<FT>& graph_b, const std::optional<py::array>& appearance_b) {
            return self.match(segments_a, graph_a, appearanceRows(appearance_a, segments_a.size()), segments_b, graph_b,
                              appearanceRows(appearance_b, segments_b.size()));
          },
          py::arg("segments_a"), py::arg("graph_a"), py::arg("appearance_a").none(true), py::arg("segments_b"),
          py::arg("graph_b"), py::arg("appearance_b").none(true),
          "Match the segments and junctions of two images.\n\n"
          "Each graph must be that of its segments, as detected. appearance_a and\n"
          "appearance_b are 2-D float arrays with one row per segment, compared by\n"
          "their Euclidean distance, such as LBD descriptors of the segments that\n"
          "directed_segments returns. Pass None for both to compare the graph\n"
          "descriptors only. Raises ValueError for inputs that do not fit.")
      .def(
          "prepare",
          [](const Matcher& self, const typename Matcher::SegmentVector& segments, const LineGraph<FT>& graph,
             const std::optional<py::array>& appearance) {
            return self.prepare(segments, graph, appearanceRows(appearance, segments.size()));
          },
          py::arg("segments"), py::arg("graph"), py::arg("appearance").none(true),
          "Do the part of the matching that concerns one image only.\n\n"
          "Takes what match takes for one image. An image that is matched to several\n"
          "others is prepared once and passed to match_views. Raises ValueError for\n"
          "inputs that do not fit.")
      .def(
          "match_views", [](const Matcher& self, const View& a, const View& b) { return self.match(a, b); },
          py::arg("a"), py::arg("b"),
          "Match the segments and junctions of two prepared images.\n\n"
          "The matches are those match returns for the images themselves. Raises\n"
          "ValueError for a view that was prepared with other settings, and for two\n"
          "views whose appearance arrays do not fit.");

  m.def(("directed_segments" + suffix).c_str(),
        [](const std::vector<LineSegment<FT>>& segments, const LineGraph<FT>& graph) {
          return directedSegments(segments, graph);
        },
        py::arg("segments"), py::arg("graph"),
        "Turn every segment the way its graph edge runs.\n\n"
        "Use the result to compute a descriptor such as LBD, which depends on the\n"
        "direction of a segment. LineGraphMatcher takes the segments as detected.");
}

template <class FT>
void bindPreset(py::module_& m, const std::string& suffix) {
  bindDescriptor<FT>(m, suffix);
  bindOptions<FT>(m, suffix);
  bindMatcher<FT>(m, suffix);
}

}  // namespace

void bind_line_graph_matcher(py::module_& m) {
  bindPreset<float>(m, "");
  bindPreset<double>(m, "_f64");
}

}  // namespace python
}  // namespace lsfm
