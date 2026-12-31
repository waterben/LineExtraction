/// @file lsd_contrib_binding.hpp
/// @brief pybind11 binding declarations for the LSD wrappers around contrib code.
///
/// LsdFGioi wraps the AGPL-3.0 LSD by Grompone von Gioi and LsdEDLZ wraps
/// EDLines, both under third-party/contrib/lsd_external. They live in their
/// own extension module, le_lsd_contrib, so that le_lsd and the MIT wheel do
/// not link non-MIT code.

#pragma once

#include <pybind11/pybind11.h>

#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

/// @brief Bind LsdFGioi<FT> — the LSD of Grompone von Gioi et al.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_fgioi(py::module_& m, const std::string& suffix);

/// @brief Bind LsdEDLZ<FT> — EDLines algorithm detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_edlz(py::module_& m, const std::string& suffix);

/// @brief Bind every contrib detector for one floating-point preset.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix (empty for default / float preset)
template <class FT>
void bind_lsd_contrib_preset(py::module_& m, const std::string& suffix);

}  // namespace python
}  // namespace lsfm
