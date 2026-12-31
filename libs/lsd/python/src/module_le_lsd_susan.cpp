/// @file module_le_lsd_susan.cpp
/// @brief pybind11 module definition for le_lsd_susan.
///
/// Holds LsdEL with the SUSAN gradient, which wraps third-party code for
/// research use only. Importing this module makes those terms apply to the
/// program that uses it; see third-party/contrib/imgproc_external/README.md.
/// It is a module of its own, so that it is not linked with the AGPL code of
/// le_lsd_contrib.

#include "lsd_binding.hpp"
#include <lsd/lsd_el_susan.hpp>
#include <pybind11/pybind11.h>

#include <stdexcept>

namespace py = pybind11;

PYBIND11_MODULE(le_lsd_susan, m) {
  // le_lsd registers LsdBase<double, Vec2>, the base class of the detector,
  // and imports le_geometry, le_imgproc and le_edge in turn.
  py::module_::import("le_lsd");

  m.doc() =
      "LsdEL with the SUSAN gradient.\n\n"
      "Not MIT licensed: the SUSAN code is for research purposes only and must\n"
      "not be sold.\n\n"
      "Example:\n"
      "    import le_lsd_susan\n\n"
      "    detector = le_lsd_susan.LsdELSusan_f64()\n"
      "    detector.detect(img)\n"
      "    segments = detector.line_segments()";

  using Susan = lsfm::ElSusanVariants<double>::Susan;
  using Detector = lsfm::python::Tracked<Susan>;

  py::class_<Detector, lsfm::LsdBase<double, lsfm::Vec2>> cls(
      m, "LsdELSusan_f64",
      "LsdEL on the SUSAN gradient, double precision.\n\n"
      "The gradient has parameters of its own, named grad_*; values() lists all.");
  cls.def(py::init<>())
      .def(
          "detect",
          // the interpreter lock is kept: the third-party code is not checked for shared state
          [](Detector& detector, const cv::Mat& image) {
            if (image.empty() || image.type() != CV_8UC1)
              throw std::invalid_argument("detect needs a non empty uint8 image with 1 channel");
            detector.detect(image.clone());
            detector.detected = true;
          },
          py::arg("image"), "Detect line segments in a uint8 grayscale image.");
  lsfm::python::def_segment_map<Susan>(cls);
}
