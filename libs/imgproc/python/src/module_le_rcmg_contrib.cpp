/// @file module_le_rcmg_contrib.cpp
/// @brief pybind11 module definition for le_rcmg_contrib.
///
/// Holds the RCMGradient classes, which wrap third-party code that is not MIT
/// licensed (Evans, all rights reserved). They are a module of their own,
/// because that code may not be distributed in a wheel. See
/// third-party/contrib/imgproc_external/README.md.

#include "rcmg_binding.hpp"
#include <opencv2/core.hpp>
#include <pybind11/pybind11.h>

namespace py = pybind11;

PYBIND11_MODULE(le_rcmg_contrib, m) {
  // le_imgproc registers ValueManager and the Gradient_f32 / Gradient_f64
  // interfaces these classes derive from.
  py::module_::import("le_imgproc");

  m.doc() =
      "Robust Colour Morphological Gradient (RCMG), third-party code.\n\n"
      "Not MIT licensed: RCMGradient and RCMGradientColor wrap RCMG (Evans, all\n"
      "rights reserved). Use them for comparison and evaluation only.";

  lsfm::python::bind_rcmg_gradient_color(m);
  lsfm::python::bind_rcmg_gradient_gray<uchar, short, int, float>(m, "");
  lsfm::python::bind_rcmg_gradient_gray<float, float, float, float>(m, "_f32");
  lsfm::python::bind_rcmg_gradient_gray<double, double, double, double>(m, "_f64");
}
