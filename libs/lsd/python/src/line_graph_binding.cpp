/// @file line_graph_binding.cpp
/// @brief pybind11 bindings of the line segment graph.

#include "line_graph_binding.hpp"

#include <cvnp/cvnp.h>
#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lsd/line_graph.hpp>
#include <lsd/lsd_base.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace py = pybind11;

namespace lsfm {
namespace python {

namespace {

/// One value per element, as a new (N,) array.
template <class T, class ITEMS, class GET>
py::array_t<T> column(const ITEMS& items, GET get) {
  py::array_t<T> ret(static_cast<py::ssize_t>(items.size()));
  auto out = ret.template mutable_unchecked<1>();
  py::ssize_t i = 0;
  for (const auto& item : items) out(i++) = static_cast<T>(get(item));
  return ret;
}

/// Points as a new (N, 2) array.
template <class FT, class ITEMS, class GET>
py::array_t<FT> pointRows(const ITEMS& items, GET get) {
  py::array_t<FT> ret({static_cast<py::ssize_t>(items.size()), py::ssize_t{2}});
  auto out = ret.template mutable_unchecked<2>();
  py::ssize_t i = 0;
  for (const auto& item : items) {
    const Vec2<FT>& p = get(item);
    out(i, 0) = p[0];
    out(i, 1) = p[1];
    ++i;
  }
  return ret;
}

/// Covariances (xx, xy, yy) as a new (N, 2, 2) array of full matrices.
template <class FT, class ITEMS, class GET>
py::array_t<FT> covarianceRows(const ITEMS& items, GET get) {
  py::array_t<FT> ret({static_cast<py::ssize_t>(items.size()), py::ssize_t{2}, py::ssize_t{2}});
  auto out = ret.template mutable_unchecked<3>();
  py::ssize_t i = 0;
  for (const auto& item : items) {
    const std::array<FT, 3>& c = get(item);
    out(i, 0, 0) = c[0];
    out(i, 0, 1) = out(i, 1, 0) = c[1];
    out(i, 1, 1) = c[2];
    ++i;
  }
  return ret;
}

void bindEnums(py::module_& m) {
  py::enum_<LineNodeType>(m, "LineNodeType", py::arithmetic(), "What a node of a line graph is.")
      .value("Endpoint", LineNodeType::Endpoint, "One segment ends here and meets no other.")
      .value("Bend", LineNodeType::Bend, "Two pieces of one edge chain in nearly the same direction.")
      .value("Corner", LineNodeType::Corner, "Two pieces of one edge chain: the edge bends here.")
      .value("L", LineNodeType::L, "Two segments of different edge chains end here.")
      .value("T", LineNodeType::T, "One segment ends on a straight line.")
      .value("Y", LineNodeType::Y, "Three segments end here, no two of them in line.")
      .value("X", LineNodeType::X, "Two straight lines cross.")
      .value("Multi", LineNodeType::Multi, "Any other meeting.");
  py::enum_<LineNodeRole>(m, "LineNodeRole", py::arithmetic(), "How a segment takes part in a node.")
      .value("Start", LineNodeRole::Start, "The directed edge starts at the node.")
      .value("End", LineNodeRole::End, "The directed edge ends at the node.")
      .value("Through", LineNodeRole::Through, "The segment passes through the node.");
}

template <class FT>
void bindOptions(py::module_& m, const std::string& suffix) {
  using Options = LineGraphOptions<FT>;
  py::class_<Options>(m, ("LineGraphOptions" + suffix).c_str(), "Settings of LineGraphBuilder; lengths are in pixels.")
      .def(py::init<>(), "Create the default settings.")
      .def_readwrite("min_length", &Options::min_length, "Shortest segment that takes part in a junction.")
      .def_readwrite("max_gap", &Options::max_gap, "Farthest a segment may end before a junction.")
      .def_readwrite("max_overshoot", &Options::max_overshoot,
                     "Farthest a segment may run past a junction and still end at it.")
      .def_readwrite("max_distance", &Options::max_distance,
                     "Farthest a junction may lie from the line of any of its segments.")
      .def_readwrite("min_angle", &Options::min_angle,
                     "Least angle between two lines that form a junction, in degrees.")
      .def_readwrite("straight_tolerance", &Options::straight_tolerance,
                     "Largest bend at which two branches count as one straight line, in degrees.")
      .def_readwrite("end_std", &Options::end_std, "Standard deviation of an end point along its line.")
      .def_readwrite("validate", &Options::validate, "Whether to dissolve junctions that fail the a-contrario test.")
      .def_readwrite("log_eps", &Options::log_eps, "Least -log10(NFA) of a junction.")
      .def_readwrite("branch_length", &Options::branch_length, "Pixels tested along each branch.")
      .def_property(
          "min_point_std", [](const Options& o) { return o.uncertainty.min_point_std; },
          [](Options& o, FT value) { o.uncertainty.min_point_std = value; },
          "Least standard deviation of a support point across its line.")
      .def_property(
          "correlation_length", [](const Options& o) { return o.uncertainty.correlation_length; },
          [](Options& o, FT value) { o.uncertainty.correlation_length = value; },
          "Number of neighboring support points that carry one independent measurement.")
      .def_property(
          "common_std", [](const Options& o) { return o.uncertainty.common_std; },
          [](Options& o, FT value) { o.uncertainty.common_std = value; },
          "Standard deviation of the error all support points of a line have in common.");
}

template <class FT>
void bindConstraints(py::module_& m, const std::string& suffix) {
  using Constraints = JunctionConstraints<FT>;
  py::class_<Constraints>(m, ("JunctionConstraints" + suffix).c_str(),
                          "Junctions as point-on-line constraints.\n\n"
                          "Junction j says that lines[offsets[j]:offsets[j + 1]] pass through one point,\n"
                          "seen at positions[j]. Every property returns a new array.")
      .def("__len__", [](const Constraints& c) { return c.nodes.size(); })
      .def_property_readonly(
          "nodes", [](const Constraints& c) { return column<std::int64_t>(c.nodes, std::identity()); },
          "(N,) index of each junction's node in the graph.")
      .def_property_readonly(
          "types", [](const Constraints& c) { return column<std::uint8_t>(c.types, std::identity()); },
          "(N,) type of each junction, a LineNodeType as an integer.")
      .def_property_readonly(
          "positions", [](const Constraints& c) { return pointRows<FT>(c.positions, std::identity()); },
          "(N, 2) image position of each junction.")
      .def_property_readonly(
          "covariances", [](const Constraints& c) { return covarianceRows<FT>(c.covariances, std::identity()); },
          "(N, 2, 2) covariance of each position.")
      .def_property_readonly(
          "occlusions",
          [](const Constraints& c) { return column<bool>(c.occlusions, [](std::uint8_t v) { return v != 0; }); },
          "(N,) whether a junction is a T, whose lines may not meet in space.")
      .def_property_readonly(
          "offsets", [](const Constraints& c) { return column<std::int64_t>(c.offsets, std::identity()); },
          "(N + 1,) start of each junction's entries in lines and roles.")
      .def_property_readonly(
          "lines", [](const Constraints& c) { return column<std::int64_t>(c.lines, std::identity()); },
          "(K,) segment indices, junction by junction.")
      .def_property_readonly(
          "roles", [](const Constraints& c) { return column<std::uint8_t>(c.roles, std::identity()); },
          "(K,) role of each entry of lines, a LineNodeRole as an integer.");
}

template <class FT>
void bindGraph(py::module_& m, const std::string& suffix) {
  using Graph = LineGraph<FT>;
  using Node = LineNode<FT>;
  using Edge = LineEdge<FT>;
  using Incidence = LineIncidence<FT>;
  py::class_<Graph>(m, ("LineGraph" + suffix).c_str(),
                    "Line segments as a directed graph.\n\n"
                    "Edge i is segment i of the detection. Every property returns a new array.")
      .def_property_readonly(
          "num_nodes", [](const Graph& g) { return g.nodes().size(); }, "Number of nodes.")
      .def_property_readonly(
          "num_edges", [](const Graph& g) { return g.edges().size(); }, "Number of edges.")
      .def_property_readonly(
          "node_types",
          [](const Graph& g) { return column<std::uint8_t>(g.nodes(), [](const Node& n) { return n.type; }); },
          "(N,) type of each node, a LineNodeType as an integer.")
      .def_property_readonly(
          "node_positions",
          [](const Graph& g) {
            return pointRows<FT>(g.nodes(), [](const Node& n) -> const Vec2<FT>& { return n.position; });
          },
          "(N, 2) sub-pixel position of each node; pixel centers have integer coordinates.")
      .def_property_readonly(
          "node_covariances",
          [](const Graph& g) {
            return covarianceRows<FT>(g.nodes(),
                                      [](const Node& n) -> const std::array<FT, 3>& { return n.covariance; });
          },
          "(N, 2, 2) covariance of each position.")
      .def_property_readonly(
          "node_log_nfas",
          [](const Graph& g) { return column<FT>(g.nodes(), [](const Node& n) { return n.log_nfa; }); },
          "(N,) -log10 of each node's number of false alarms.")
      .def_property_readonly(
          "node_validated",
          [](const Graph& g) { return column<bool>(g.nodes(), [](const Node& n) { return n.validated; }); },
          "(N,) whether a node passed the a-contrario test.")
      .def_property_readonly(
          "node_occlusions",
          [](const Graph& g) { return column<bool>(g.nodes(), [](const Node& n) { return n.occlusion; }); },
          "(N,) whether a node may come from one object in front of another.")
      .def_property_readonly(
          "node_offsets",
          [](const Graph& g) {
            std::vector<std::size_t> offsets{0};
            for (const Node& n : g.nodes()) offsets.push_back(n.first + n.count);
            return column<std::int64_t>(offsets, std::identity());
          },
          "(N + 1,) start of each node's entries in the incidence arrays.")
      .def_property_readonly(
          "incidence_lines",
          [](const Graph& g) {
            return column<std::int64_t>(g.incidences(), [](const Incidence& i) { return i.line; });
          },
          "(K,) segment of each incidence.")
      .def_property_readonly(
          "incidence_roles",
          [](const Graph& g) {
            return column<std::uint8_t>(g.incidences(), [](const Incidence& i) { return i.role; });
          },
          "(K,) role of each incidence, a LineNodeRole as an integer.")
      .def_property_readonly(
          "incidence_positions",
          [](const Graph& g) { return column<FT>(g.incidences(), [](const Incidence& i) { return i.position; }); },
          "(K,) node position along the directed edge, in pixels from its start.")
      .def_property_readonly(
          "incidence_distances",
          [](const Graph& g) { return column<FT>(g.incidences(), [](const Incidence& i) { return i.distance; }); },
          "(K,) signed distance of the node to the segment's line.")
      .def_property_readonly(
          "edge_nodes",
          [](const Graph& g) {
            py::array_t<std::int64_t> ret({static_cast<py::ssize_t>(g.edges().size()), py::ssize_t{2}});
            auto out = ret.template mutable_unchecked<2>();
            py::ssize_t i = 0;
            for (const Edge& e : g.edges()) {
              out(i, 0) = static_cast<std::int64_t>(e.start);
              out(i, 1) = static_cast<std::int64_t>(e.end);
              ++i;
            }
            return ret;
          },
          "(M, 2) start and end node of each edge; the brighter side is on its right.")
      .def_property_readonly(
          "edge_chains",
          [](const Graph& g) { return column<std::int64_t>(g.edges(), [](const Edge& e) { return e.chain; }); },
          "(M,) edge chain each segment was split from, -1 if unknown.")
      .def_property_readonly(
          "edge_reversed",
          [](const Graph& g) { return column<bool>(g.edges(), [](const Edge& e) { return e.reversed; }); },
          "(M,) whether an edge runs from its segment's end point to its start point.")
      .def_property_readonly(
          "edge_contrasts",
          [](const Graph& g) { return column<FT>(g.edges(), [](const Edge& e) { return e.contrast; }); },
          "(M,) mean gradient across each segment.")
      .def_property_readonly(
          "edge_occluders",
          [](const Graph& g) { return column<bool>(g.edges(), [](const Edge& e) { return e.occluder; }); },
          "(M,) whether a segment is the bar of a T.")
      .def_property_readonly(
          "edge_contrast_reversals",
          [](const Graph& g) { return column<bool>(g.edges(), [](const Edge& e) { return e.contrast_reversal; }); },
          "(M,) whether a straight continuation of a segment has the opposite contrast.")
      .def("constraints", &Graph::constraints, py::arg("validated_only") = true,
           "Export the junctions as point-on-line constraints, without endpoints and bends.");
}

template <class FT, class DETECTOR>
LineGraph<FT> buildFrom(const LineGraphBuilder<FT>& self, const DETECTOR& detector) {
  return self.build(detector);
}

template <class FT>
void bindBuilder(py::module_& m, const std::string& suffix) {
  using Builder = LineGraphBuilder<FT>;
  constexpr const char* kDoc =
      "Build the graph of the detector's last detection.\n\n"
      "Support points, edge chains and gradients are used where the detector offers them.";
  py::class_<Builder>(m, ("LineGraphBuilder" + suffix).c_str(), "Builds a LineGraph from detected line segments.")
      .def(py::init<const LineGraphOptions<FT>&>(), py::arg("options") = LineGraphOptions<FT>(),
           "Create a builder; raises ValueError for settings out of range.")
      // the first overload that fits is taken, so the detectors with support points come before their base
      .def("build", &buildFrom<FT, LsdEL<FT>>, py::arg("detector"), kDoc)
      .def("build", &buildFrom<FT, LsdEP<FT>>, py::arg("detector"), kDoc)
      .def("build", &buildFrom<FT, LsdCC<FT>>, py::arg("detector"), kDoc)
      .def("build", &buildFrom<FT, LsdCP<FT>>, py::arg("detector"), kDoc)
      .def("build", &buildFrom<FT, LsdBase<FT, Vec2>>, py::arg("detector"), kDoc)
      .def(
          "build",
          [](const Builder& self, const typename Builder::SegmentVector& segments, const cv::Mat& gx,
             const cv::Mat& gy) { return self.build(segments, gx, gy); },
          py::arg("segments"), py::arg("gx") = cv::Mat(), py::arg("gy") = cv::Mat(),
          "Build the graph of segments without support points.\n\n"
          "Without the gradients gx and gy no junction is validated.");
}

template <class FT>
void bindPreset(py::module_& m, const std::string& suffix) {
  bindOptions<FT>(m, suffix);
  bindConstraints<FT>(m, suffix);
  bindGraph<FT>(m, suffix);
  bindBuilder<FT>(m, suffix);
}

}  // namespace

void bind_line_graph(py::module_& m) {
  bindEnums(m);
  bindPreset<float>(m, "");
  bindPreset<double>(m, "_f64");
}

}  // namespace python
}  // namespace lsfm
