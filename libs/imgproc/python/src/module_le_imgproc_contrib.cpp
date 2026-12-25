/// @file module_le_imgproc_contrib.cpp
/// @brief pybind11 module definition for le_imgproc_contrib.
///
/// Holds SusanGradient, which wraps third-party code that is not MIT licensed
/// (SUSAN, Crown Copyright, research use only). See
/// third-party/contrib/imgproc_external/README.md.

#include "susan_binding.hpp"
#include <pybind11/pybind11.h>

namespace py = pybind11;

PYBIND11_MODULE(le_imgproc_contrib, m) {
  // le_imgproc registers ValueManager, which SusanGradient derives from.
  py::module_::import("le_imgproc");

  m.doc() =
      "LineExtraction gradient operators that wrap third-party code.\n\n"
      "Not MIT licensed: SusanGradient wraps SUSAN (Crown Copyright, issued for\n"
      "research purposes only, must not be sold).";

  lsfm::python::bind_susan_gradient(m);
}
