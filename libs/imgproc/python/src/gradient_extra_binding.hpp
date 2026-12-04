/// @file gradient_extra_binding.hpp
/// @brief pybind11 binding declarations for SusanGradient and RCMGradient.
///
/// These wrap non-MIT code under third-party/contrib/imgproc_external and are
/// registered by the le_imgproc_contrib module only.

#pragma once

#include <pybind11/pybind11.h>

#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

/// @brief Bind SusanGradient (uchar only, non-templated call).
/// @param m The pybind11 module
void bind_susan_gradient(py::module_& m);

/// @brief Bind RCMGradient<uchar,3,...> (3-channel color RCMG).
/// @param m The pybind11 module
void bind_rcmg_gradient_color(py::module_& m);

/// @brief Bind RCMGradient<IT,1,...> (single-channel RCMG).
/// @tparam IT Input pixel type
/// @tparam GT Gradient type
/// @tparam MT Magnitude type
/// @tparam DT Direction type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class IT, class GT, class MT, class DT>
void bind_rcmg_gradient_gray(py::module_& m, const std::string& suffix);

}  // namespace python
}  // namespace lsfm
