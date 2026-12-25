/// @file susan_binding.cpp
/// @brief pybind11 bindings for SusanGradient.
///
/// It wraps third-party code that is not MIT licensed (SUSAN: Crown Copyright,
/// research use), so it is built into le_imgproc_contrib and not into
/// le_imgproc.
///
/// The magnitude type (MT) differs from the standard filter presets, so the
/// class is bound with ValueManager as the pybind11 base rather than reusing
/// the preset GradientI registration.
///
///   | Class                   | IT     | GT    | MT    | DT    | Suffix |
///   |-------------------------|--------|-------|-------|-------|--------|
///   | SusanGradient           | uchar  | short | short | float | (none) |

#include "susan_binding.hpp"

#include "filter_binding.hpp"
#include <cvnp/cvnp.h>
#include <imgproc/susan.hpp>
#include <pybind11/pybind11.h>

#include <limits>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// SusanGradient  (uchar input only, MT=short)
// ============================================================================

void bind_susan_gradient(py::module_& m) {
  using Susan = SusanGradient<short, short, float>;

  py::class_<Susan, ValueManager>(m, "SusanGradient",
                                  "SUSAN edge detector and gradient operator.\n\n"
                                  "Detects edges by examining local brightness consistency\n"
                                  "within a circular mask, producing robust edge responses.\n"
                                  "Input: CV_8UC1 (uint8 grayscale only).\n\n"
                                  "Parameters (via set_value):\n"
                                  "    'grad_brightness_th': Brightness threshold [0-256] (default: 20)\n"
                                  "    'grad_small_kernel': Use 3x3 kernel (default: false)\n"
                                  "    'grad_max_no': Max response normalization (default: 2650)")
      .def(py::init<short, bool, short, uchar, uchar>(), py::arg("brightness_th") = static_cast<short>(20),
           py::arg("small_kernel") = false, py::arg("max_no") = static_cast<short>(2650),
           py::arg("int_lower") = std::numeric_limits<uchar>::lowest(),
           py::arg("int_upper") = std::numeric_limits<uchar>::max(), "Construct SUSAN gradient operator.")
      .def("process", static_cast<void (Susan::*)(const cv::Mat&)>(&Susan::process), py::arg("img"),
           "Process grayscale image (CV_8UC1).")
      .def("magnitude", &Susan::magnitude, "Get magnitude image.")
      .def("direction", &Susan::direction, "Get direction image.")
      .def("gx", &Susan::gx, "Get X-gradient image.")
      .def("gy", &Susan::gy, "Get Y-gradient image.")
      .def("magnitude_range", &Susan::magnitudeRange, "Get magnitude value range.")
      .def("direction_range", &Susan::directionRange, "Get direction value range.")
      .def("gradient_range", &Susan::gradientRange, "Get gradient component range.")
      .def("name", &Susan::name, "Get filter name.")
      .def("results", &Susan::results, "Get all filter outputs as dict.")
      .def("intensity_range", &Susan::intensityRange, "Get input intensity range.");
}

}  // namespace python
}  // namespace lsfm
