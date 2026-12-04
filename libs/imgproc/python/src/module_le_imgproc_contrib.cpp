/// @file module_le_imgproc_contrib.cpp
/// @brief pybind11 module definition for le_imgproc_contrib.
///
/// Holds the gradient operators that wrap third-party code which is not MIT
/// licensed: SusanGradient (SUSAN, Crown Copyright, research use only) and
/// the RCMGradient classes (Evans, all rights reserved). See
/// third-party/contrib/imgproc_external/README.md.

#include "gradient_extra_binding.hpp"
#include <opencv2/core.hpp>
#include <pybind11/pybind11.h>

namespace py = pybind11;

PYBIND11_MODULE(le_imgproc_contrib, m) {
  // le_imgproc registers ValueManager and the Gradient_f32 / Gradient_f64
  // interfaces these classes derive from.
  py::module_::import("le_imgproc");

  m.doc() =
      "LineExtraction gradient operators that wrap third-party code.\n\n"
      "Not MIT licensed: SusanGradient wraps SUSAN (Crown Copyright, research\n"
      "use only), RCMGradient and RCMGradientColor wrap RCMG (Evans, all rights\n"
      "reserved). Use them for comparison and evaluation only.";

  lsfm::python::bind_susan_gradient(m);
  lsfm::python::bind_rcmg_gradient_color(m);
  lsfm::python::bind_rcmg_gradient_gray<uchar, short, int, float>(m, "");
  lsfm::python::bind_rcmg_gradient_gray<float, float, float, float>(m, "_f32");
  lsfm::python::bind_rcmg_gradient_gray<double, double, double, double>(m, "_f64");
}
