/// @file susan_binding.hpp
/// @brief pybind11 binding declarations for SusanGradient.
///
/// It wraps non-MIT code under third-party/contrib/imgproc_external and is
/// registered by the le_imgproc_contrib module only.

#pragma once

#include <pybind11/pybind11.h>

namespace py = pybind11;

namespace lsfm {
namespace python {

/// @brief Bind SusanGradient (uchar only, non-templated call).
/// @param m The pybind11 module
void bind_susan_gradient(py::module_& m);

}  // namespace python
}  // namespace lsfm
