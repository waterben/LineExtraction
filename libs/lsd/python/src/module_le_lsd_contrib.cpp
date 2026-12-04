/// @file module_le_lsd_contrib.cpp
/// @brief pybind11 module definition for le_lsd_contrib.
///
/// Holds the line segment detectors that wrap third-party code which is not
/// MIT licensed: LsdFGioi (AGPL-3.0 LSD by Grompone von Gioi) and LsdEDLZ
/// (EDLines). Importing this module makes the license of that code apply to
/// the program that uses it; see third-party/contrib/lsd_external/README.md.
///
///   | Suffix | FT     | Python example       |
///   |--------|--------|----------------------|
///   | (none) | float  | LsdFGioi()           |
///   | _f64   | double | LsdFGioi_f64()       |

#include "lsd_contrib_binding.hpp"
#include <pybind11/pybind11.h>

namespace py = pybind11;

PYBIND11_MODULE(le_lsd_contrib, m) {
  // le_lsd registers LsdBase<FT, Vec2>, the base class of both detectors,
  // and imports le_geometry, le_imgproc and le_edge in turn.
  py::module_::import("le_lsd");

  m.doc() =
      "LineExtraction line segment detectors that wrap third-party code.\n\n"
      "Not MIT licensed: LsdFGioi wraps the AGPL-3.0 LSD by Grompone von Gioi,\n"
      "LsdEDLZ wraps EDLines. Use them for comparison and evaluation only.\n\n"
      "Example:\n"
      "    import le_lsd_contrib\n\n"
      "    detector = le_lsd_contrib.LsdFGioi()\n"
      "    detector.detect(img)\n"
      "    segments = detector.line_segments()";

  lsfm::python::bind_lsd_contrib_preset<float>(m, "");
  lsfm::python::bind_lsd_contrib_preset<double>(m, "_f64");
}
