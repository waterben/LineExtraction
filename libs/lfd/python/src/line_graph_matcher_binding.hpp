/// @file line_graph_matcher_binding.hpp
/// @brief pybind11 bindings of the line graph descriptor and matcher.
///
/// Segments and graphs are those of le_geometry and le_lsd; descriptors and
/// matches are read as NumPy arrays.

#pragma once

#include <pybind11/pybind11.h>

namespace py = pybind11;

namespace lsfm {
namespace python {

/// @brief Bind the line graph descriptor and matcher for float (no suffix) and double (`_f64`).
///
/// Import le_geometry and le_lsd first, whose types the signatures name.
/// @param m The pybind11 module to add bindings to
void bind_line_graph_matcher(py::module_& m);

}  // namespace python
}  // namespace lsfm
