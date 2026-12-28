/// @file lsd_binding.hpp
/// @brief pybind11 binding declarations for the LSD (Line Segment Detector) hierarchy.
///
/// Provides both non-templated bindings (DataDescriptorEntry) and templated
/// binding functions that can be instantiated for different floating-point
/// type (FT) presets.
///
/// Line and LineSegment geometry types are provided by le_geometry and
/// imported at module load time — they are NOT re-registered here.
///
/// ## Preset system
///
/// Each preset maps to a specific floating-point type:
///
///   - FT=float  (suffix "")    — default preset
///   - FT=double (suffix "_f64") — double-precision preset
///
/// A string suffix is appended to every Python class name to disambiguate
/// the preset.  The default (float) preset uses an empty suffix so the
/// Python names remain short and backwards-compatible.
///
/// ## Adding a new preset
///
/// 1. Add explicit template instantiations in lsd_binding.cpp.
/// 2. Call bind_lsd_preset<FT>(m, "_suffix") in the module.

#pragma once

#include <cvnp/cvnp.h>
#include <edge/segment_map.hpp>
#include <lsd/lsd_base.hpp>
#include <pybind11/pybind11.h>

#include <stdexcept>
#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// Non-templated: shared core types (DataDescriptorEntry)
// ============================================================================

/// @brief Bind DataDescriptorEntry and related shared types.
/// @param m The pybind11 module to add bindings to
void bind_lsd_core_types(py::module_& m);

// ============================================================================
// Templated: detector base class bindings
// ============================================================================

/// @brief Bind LdBase<FT> abstract line detector interface.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_ld_base(py::module_& m, const std::string& suffix);

/// @brief Bind LsdBase<FT> abstract line segment detector interface.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_base(py::module_& m, const std::string& suffix);

// ============================================================================
// Templated: concrete detector bindings
// ============================================================================

/// @brief Bind LsdCC<FT> — connected component line segment detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_cc(py::module_& m, const std::string& suffix);

/// @brief Bind LsdCP<FT> — connected component with pattern detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_cp(py::module_& m, const std::string& suffix);

/// @brief Bind LsdBurns<FT> — Burns algorithm detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_burns(py::module_& m, const std::string& suffix);

/// @brief Bind LsdFBW<FT> — Fast region-growing detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_fbw(py::module_& m, const std::string& suffix);

/// @brief Bind LsdEL<FT> — Edge Linking detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_el(py::module_& m, const std::string& suffix);

/// @brief Bind LsdEP<FT> — Edge Pattern detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_ep(py::module_& m, const std::string& suffix);

/// @brief Bind LsdHoughP<FT> — Probabilistic Hough Transform detector.
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class FT>
void bind_lsd_houghp(py::module_& m, const std::string& suffix);

// ============================================================================
// Detectors that exist in double precision only
// ============================================================================

/// @brief A detector that knows whether it has detected.
///
/// The filters of some edge sources have gradients of their own size before the
/// first image, so the detector's layers do not tell.
/// @tparam DET Detector type
template <class DET>
struct Tracked : DET {
  bool detected{false};  ///< Whether detect() of the Python class has run.
};

/// @brief Bind a default constructed detector whose detect() checks the image.
///
/// detect() reads a copy of the image, without the interpreter lock, so that
/// no layer of the detector refers to the caller's array.
///
/// @tparam DET Detector type, a double precision line segment detector
/// @param m The pybind11 module
/// @param name Python class name
/// @param doc Docstring of the class
/// @param channels Number of channels the images of detect() have
/// @return The registered class, to add methods to
template <class DET>
py::class_<Tracked<DET>, LsdBase<double, Vec2>> bind_checked_detector(py::module_& m,
                                                                      const char* name,
                                                                      const std::string& doc,
                                                                      int channels = 1) {
  py::class_<Tracked<DET>, LsdBase<double, Vec2>> cls(m, name, doc.c_str());
  cls.def(py::init<>())
      .def(
          "detect",
          [channels](Tracked<DET>& detector, const cv::Mat& image) {
            if (image.empty() || image.depth() != CV_8U || image.channels() != channels)
              throw std::invalid_argument("detect needs a non empty uint8 image with " + std::to_string(channels) +
                                          (channels == 1 ? " channel" : " channels"));
            py::gil_scoped_release release;
            detector.detect(image.clone());
            detector.detected = true;
          },
          py::arg("image"),
          channels == 1 ? "Detect line segments in a uint8 grayscale image."
                        : "Detect line segments in a uint8 color image.");
  return cls;
}

/// @brief Add segment_map() to the class of an edge linking detector.
/// @tparam DET Edge linking detector type, as LsdEL
/// @param cls The registered class
template <class DET>
void def_segment_map(py::class_<Tracked<DET>, LsdBase<double, Vec2>>& cls) {
  cls.def(
      "segment_map",
      [](const Tracked<DET>& detector) {
        // LsdBase.detect runs a detection too, which its pixels then show
        const bool none = !detector.detected && detector.indexes().empty();
        return segmentMap(detector.segments(), detector.indexes(),
                          none ? cv::Size() : detector.edgeSource().gx().size());
      },
      py::call_guard<py::gil_scoped_release>(),
      "Get a new int32 image holding at each pixel the index of its edge segment, and -1 outside every segment.\n"
      "It is empty before the first detect.");
}

/// @brief Bind LsdED_f64, LsdES_f64 and LsdHough_f64.
/// @param m The pybind11 module
void bind_lsd_further(py::module_& m);

/// @brief Bind the MIT licensed LsdEL variants, LsdEL<name>_f64.
/// @param m The pybind11 module
void bind_lsd_variants(py::module_& m);

/// @brief Convenience: bind all LSD types for one FT preset.
///
/// Calls bind_ld_base, bind_lsd_base, and all concrete detector binders
/// with the given FT type. Line and LineSegment types are provided by
/// le_geometry and must be imported before calling this function.
///
/// @tparam FT Floating-point type
/// @param m The pybind11 module
/// @param suffix Python class name suffix (empty for default / float preset)
template <class FT>
void bind_lsd_preset(py::module_& m, const std::string& suffix);

}  // namespace python
}  // namespace lsfm
