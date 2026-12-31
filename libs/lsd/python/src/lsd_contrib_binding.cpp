/// @file lsd_contrib_binding.cpp
/// @brief pybind11 bindings for LsdFGioi and LsdEDLZ (third-party contrib code).
///
/// The base class LsdBase<FT, Vec2> is registered by le_lsd, which the
/// le_lsd_contrib module imports before calling these binders.

#include "lsd_contrib_binding.hpp"

#include <cvnp/cvnp.h>
#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lsd/lsd_base.hpp>
#include <lsd/lsd_edlz.hpp>
#include <lsd/lsd_fgioi.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <memory>
#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// LsdFGioi<FT>
// ============================================================================

template <class FT>
void bind_lsd_fgioi(py::module_& m, const std::string& suffix) {
  using Det = LsdFGioi<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdFGioi" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("LSD line segment detector" + suffix +
                         " of Grompone von Gioi et al.\n\n"
                         "Uses Number of False Alarms (NFA) principle for\n"
                         "statistical validation of line segments.\n\n"
                         "Parameters (via set_value):\n"
                         "    'quant_error': Gradient quantization error\n"
                         "    'angle_th': Gradient angle tolerance (degrees)\n"
                         "    'log_eps': NFA epsilon (logarithmic)\n"
                         "    'density_th': Min density of aligned region\n"
                         "    'bins': Number of gradient magnitude bins")
                            .c_str())
      .def(py::init<FT, FT, FT, FT, int>(), py::arg("quant") = static_cast<FT>(2),
           py::arg("ang_th") = static_cast<FT>(22.5), py::arg("log_eps") = static_cast<FT>(0),
           py::arg("density_th") = static_cast<FT>(0.7), py::arg("n_bins") = 1024,
           "Construct FGioi detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.")
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal);
}

// ============================================================================
// LsdEDLZ<FT> — non-copyable, needs special handling
// ============================================================================

template <class FT>
void bind_lsd_edlz(py::module_& m, const std::string& suffix) {
  using Det = LsdEDLZ<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdEDLZ" + suffix;

  // LsdEDLZ is non-copyable (raw pointer member), so we use
  // std::unique_ptr as the holder type.
  py::class_<Det, Base, std::unique_ptr<Det>>(m, cls.c_str(),
                                              ("EDLines line segment detector" + suffix +
                                               ".\n\n"
                                               "Uses Edge Drawing algorithm for edge detection\n"
                                               "followed by line segment fitting and NFA validation.\n\n"
                                               "Parameters (via set_value):\n"
                                               "    'grad_th': Gradient threshold\n"
                                               "    'anchor_th': Anchor threshold\n"
                                               "    'scan_int': Scan intervals\n"
                                               "    'min_len': Minimum line length\n"
                                               "    'fit_error': Line fit error threshold\n"
                                               "    'validate': Use NFA validation")
                                                  .c_str())
      .def(py::init<FT, FT, int, int, FT, bool>(), py::arg("gradient_threshold") = static_cast<FT>(10),
           py::arg("anchor_threshold") = static_cast<FT>(2), py::arg("scan_intervals") = 2,
           py::arg("min_line_len") = 15, py::arg("line_fit_err_threshold") = static_cast<FT>(2),
           py::arg("validate") = false, "Construct EDLines detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.")
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal);
}

// ============================================================================
// Convenience preset binder
// ============================================================================

template <class FT>
void bind_lsd_contrib_preset(py::module_& m, const std::string& suffix) {
  bind_lsd_fgioi<FT>(m, suffix);
  bind_lsd_edlz<FT>(m, suffix);
}

template void bind_lsd_fgioi<float>(py::module_&, const std::string&);
template void bind_lsd_edlz<float>(py::module_&, const std::string&);
template void bind_lsd_contrib_preset<float>(py::module_&, const std::string&);
template void bind_lsd_fgioi<double>(py::module_&, const std::string&);
template void bind_lsd_edlz<double>(py::module_&, const std::string&);
template void bind_lsd_contrib_preset<double>(py::module_&, const std::string&);

}  // namespace python
}  // namespace lsfm
