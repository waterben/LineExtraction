/// @file line_graph_binding.hpp
/// @brief pybind11 bindings of the line segment graph.
///
/// Exposes LineGraphBuilder, its options and the graph. Nodes, edges and
/// junction constraints are read as NumPy arrays, one row per element.

#pragma once

#include <pybind11/pybind11.h>

namespace py = pybind11;

namespace lsfm {
namespace python {

/// @brief Bind the line graph for float (no suffix) and double (`_f64`).
///
/// Call it after the detectors are bound, whose types its signatures name.
/// @param m The pybind11 module to add bindings to
void bind_line_graph(py::module_& m);

}  // namespace python
}  // namespace lsfm
