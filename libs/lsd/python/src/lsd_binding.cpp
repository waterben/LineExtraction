/// @file lsd_binding.cpp
/// @brief Templated pybind11 bindings for the LSD (Line Segment Detector) hierarchy.
///
/// Implements the templated binding functions declared in lsd_binding.hpp
/// and provides explicit template instantiations for the standard presets:
///
///   | Suffix  | FT     |
///   |---------|--------|
///   | (none)  | float  |
///   | _f64    | double |

#include "lsd_binding.hpp"

#include <cvnp/cvnp.h>
#include <edge/edge_drawing.hpp>
#include <edge/edge_simple.hpp>
#include <edge/segment_map.hpp>
#include <geometry/line.hpp>
#include <geometry/point.hpp>
#include <lsd/ld_base.hpp>
#include <lsd/lsd_base.hpp>
#include <lsd/lsd_burns.hpp>
#include <lsd/lsd_cc.hpp>
#include <lsd/lsd_cp.hpp>
#include <lsd/lsd_el.hpp>
#include <lsd/lsd_ep.hpp>
#include <lsd/lsd_fbw.hpp>
#include <lsd/lsd_hcv.hpp>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// Core type bindings (non-templated, called once)
// ============================================================================

void bind_lsd_core_types(py::module_& m) {
  // --- DataDescriptorEntry ---
  py::class_<DataDescriptorEntry>(m, "DataDescriptorEntry",
                                  "Descriptor for an auxiliary image data layer.\n\n"
                                  "Each entry associates a name and description with\n"
                                  "a layer of processed image data (e.g., gradient,\n"
                                  "edge map, segment map).")
      .def(py::init<const std::string&, const std::string&>(), py::arg("name") = "", py::arg("description") = "",
           "Construct a data descriptor entry.")
      .def_readwrite("name", &DataDescriptorEntry::name, "Name of the data layer.")
      .def_readwrite("description", &DataDescriptorEntry::description, "Human-readable description.")
      .def("__repr__", [](const DataDescriptorEntry& e) {
        return "DataDescriptorEntry(name='" + e.name + "', description='" + e.description + "')";
      });

  // --- LSD flag constants ---
  // CC flags
  m.attr("CC_FIND_NEAR_COMPLEX") = static_cast<int>(CC_FIND_NEAR_COMPLEX);
  m.attr("CC_CORNER_RULE") = static_cast<int>(CC_CORNER_RULE);
  m.attr("CC_ADD_THICK_PIXELS") = static_cast<int>(CC_ADD_THICK_PIXELS);

  // Burns flags
  m.attr("BURNS_NMS") = static_cast<int>(BURNS_NMS);

  // FBW flags
  m.attr("FBW_NMS") = static_cast<int>(FBW_NMS);
  m.attr("FBW_PATAN") = static_cast<int>(FBW_PATAN);

  // EL flags
  m.attr("EL_USE_NFA") = static_cast<int>(EL_USE_NFA);
  m.attr("EL_USE_PRECISE_SPE") = static_cast<int>(EL_USE_PRECISE_SPE);

  // EP flags
  m.attr("EP_USE_PRECISE_SPE") = static_cast<int>(EP_USE_PRECISE_SPE);
}

// ============================================================================
// LdBase<FT> binding (abstract line detector)
// ============================================================================

template <class FT>
void bind_ld_base(py::module_& m, const std::string& suffix) {
  using Base = LdBase<FT, Vec2>;
  const std::string cls = "LdBase" + suffix;

  py::class_<Base, ValueManager>(m, cls.c_str(),
                                 ("Abstract base for line detectors" + suffix +
                                  ".\n\n"
                                  "Defines the interface for all line detection algorithms.\n"
                                  "Call detect(image) then access results via lines(),\n"
                                  "image_data_descriptor(), and image_data().")
                                     .c_str())
      .def("detect", static_cast<void (Base::*)(const cv::Mat&)>(&Base::detect), py::arg("image"),
           "Detect lines in a grayscale input image.", py::call_guard<py::gil_scoped_release>())
      .def("lines", &Base::lines, py::return_value_policy::reference_internal, "Get detected lines.")
      .def("image_data_descriptor", &Base::imageDataDescriptor, py::return_value_policy::reference_internal,
           "Get descriptors for auxiliary image data layers.")
      .def("image_data", static_cast<const typename Base::ImageData& (Base::*)() const>(&Base::imageData),
           py::return_value_policy::reference_internal, "Get all auxiliary image data from the last detection.",
           py::call_guard<py::gil_scoped_release>())
      .def(
          "image_data_by_name", [](const Base& self, const std::string& name) { return self.imageData(name); },
          py::arg("name"), "Get a single auxiliary image data layer by name.",
          py::call_guard<py::gil_scoped_release>());
}

// ============================================================================
// LsdBase<FT> binding (abstract line segment detector)
// ============================================================================

template <class FT>
void bind_lsd_base(py::module_& m, const std::string& suffix) {
  using Base = LsdBase<FT, Vec2>;
  using LdB = LdBase<FT, Vec2>;
  const std::string cls = "LsdBase" + suffix;

  py::class_<Base, LdB>(m, cls.c_str(),
                        ("Abstract base for line segment detectors" + suffix +
                         ".\n\n"
                         "Extends LdBase with line segment and endpoint access.\n"
                         "Call detect(image) then access results via line_segments(),\n"
                         "end_points(), or lines().")
                            .c_str())
      .def("line_segments", &Base::lineSegments, py::return_value_policy::reference_internal,
           "Get detected line segments with full geometric information.")
      .def(
          "end_points",
          [](const Base& det) {
            // lsfm::Vec4 has no pybind11 type caster; return plain tuples.
            py::list out;
            for (const auto& ep : det.endPoints()) {
              out.append(py::make_tuple(ep[0], ep[1], ep[2], ep[3]));
            }
            return out;
          },
          "Get line endpoints as (x1, y1, x2, y2) tuples.")
      .def(
          "line_segments_array",
          [](const Base& det) {
            const auto& segments = det.lineSegments();
            py::array_t<FT> out({static_cast<py::ssize_t>(segments.size()), py::ssize_t{6}});
            auto rows = out.template mutable_unchecked<2>();
            py::ssize_t row = 0;
            for (const auto& segment : segments) {
              const auto start = segment.startPoint();
              const auto end = segment.endPoint();
              rows(row, 0) = getX(start);
              rows(row, 1) = getY(start);
              rows(row, 2) = getX(end);
              rows(row, 3) = getY(end);
              rows(row, 4) = segment.normalX();
              rows(row, 5) = segment.normalY();
              ++row;
            }
            return out;
          },
          "Get the line segments as a new (n, 6) array with x1, y1, x2, y2, normal_x, normal_y per line.")
      .def("lines", &Base::lines, py::return_value_policy::reference_internal,
           "Get detected lines (converted from segments).");
}

// ============================================================================
// LsdCC<FT>
// ============================================================================

template <class FT>
void bind_lsd_cc(py::module_& m, const std::string& suffix) {
  using Det = LsdCC<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdCC" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Connected component line segment detector" + suffix +
                         ".\n\n"
                         "Detects line segments by linking edge pixels into\n"
                         "connected components, then splitting and fitting.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'edge_min_pixels': Min supporting pixels\n"
                         "    'edge_max_gap': Maximum gap in pixels\n"
                         "    'split_error_distance': Max split error\n"
                         "    'line_flags': Detection flags (CC_* constants)")
                            .c_str())
      .def(py::init<FT, FT, int, int, FT, int>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("min_pix") = 10, py::arg("max_gap") = 0,
           py::arg("err_dist") = static_cast<FT>(2), py::arg("flags") = 0, "Construct CC detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>());
}

// ============================================================================
// LsdCP<FT>
// ============================================================================

template <class FT>
void bind_lsd_cp(py::module_& m, const std::string& suffix) {
  using Det = LsdCP<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdCP" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Connected component with pattern line segment detector" + suffix +
                         ".\n\n"
                         "Extends CC detection with pattern-based linking.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'edge_min_pixels': Min supporting pixels\n"
                         "    'edge_max_gap': Maximum gap\n"
                         "    'split_error_distance': Max split error\n"
                         "    'edge_pattern_tolerance': Pixels a primitive may change before a new pattern starts\n"
                         "    'line_flags': Detection flags (1: complex near search, 2: corner rule,\n"
                         "        4: merge instead of split)")
                            .c_str())
      .def(py::init<FT, FT, int, int, FT, int, int>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("min_pix") = 10, py::arg("max_gap") = 0,
           py::arg("err_dist") = static_cast<FT>(2), py::arg("pat_tol") = 2, py::arg("flags") = 0,
           "Construct CP detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>())
      .def(
          "pattern_map",
          [](const Det& det) { return segmentMap(det.patterns(), det.indexes(), det.grad().gx().size()); },
          py::call_guard<py::gil_scoped_release>(),
          "Get a new int32 image holding at each pixel the index of its pattern, and -1 outside every pattern.");
}

// ============================================================================
// LsdBurns<FT>
// ============================================================================

template <class FT>
void bind_lsd_burns(py::module_& m, const std::string& suffix) {
  using Det = LsdBurns<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdBurns" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Burns algorithm line segment detector" + suffix +
                         ".\n\n"
                         "Classic 'Extracting Straight Lines' algorithm using\n"
                         "gradient-based edge segmentation and CC analysis.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'edge_min_pixels': Min supporting pixels\n"
                         "    'edge_partitions': Number of gradient direction partitions\n"
                         "    'line_flags': Detection flags (BURNS_NMS)")
                            .c_str())
      .def(py::init<FT, FT, int, int, int>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("min_pix") = 5, py::arg("part_num") = 12,
           py::arg("flags") = 0, "Construct Burns detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>());
}

// ============================================================================
// LsdFBW<FT>
// ============================================================================

template <class FT>
void bind_lsd_fbw(py::module_& m, const std::string& suffix) {
  using Det = LsdFBW<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdFBW" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Fast region-growing line segment detector (FBW)" + suffix +
                         ".\n\n"
                         "Detects line segments by growing aligned regions from\n"
                         "seed pixels, then fitting line segments.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'edge_min_pixels': Min supporting pixels\n"
                         "    'angle_th': Gradient angle tolerance (degrees)\n"
                         "    'line_flags': Detection flags (FBW_NMS, FBW_PATAN for the faster atan2)")
                            .c_str())
      .def(py::init<FT, FT, int, FT, int>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("min_pix") = 0,
           py::arg("ang_th") = static_cast<FT>(22.5), py::arg("flags") = 0, "Construct FBW detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>());
}

// ============================================================================
// LsdEL<FT> — Edge Linking detector
// ============================================================================

template <class FT>
void bind_lsd_el(py::module_& m, const std::string& suffix) {
  using Det = LsdEL<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdEL" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Edge linking line segment detector" + suffix +
                         ".\n\n"
                         "Combines edge linking with NFA validation and\n"
                         "sub-pixel estimation for high-quality detection.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'edge_min_pixels': Min edge segment pixels\n"
                         "    'split_error_distance': Split distance\n"
                         "    'split_min_length': Min pixels of a segment after a split\n"
                         "    'nfa_log_e': NFA acceptance threshold, -log10(epsilon)\n"
                         "    'line_flags': Flags (EL_USE_NFA, EL_USE_PRECISE_SPE)")
                            .c_str())
      .def(py::init<FT, FT, int, FT, int, FT, int>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("min_pix") = 10, py::arg("dist") = static_cast<FT>(2),
           py::arg("min_len") = 5, py::arg("log_eps") = static_cast<FT>(0), py::arg("flags") = 0,
           "Construct EL detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>())
      .def(
          "segment_map",
          [](const Det& det) { return segmentMap(det.segments(), det.indexes(), det.edgeSource().gx().size()); },
          py::call_guard<py::gil_scoped_release>(),
          "Get a new int32 image holding at each pixel the index of its edge segment, and -1 outside every segment.");
}

// ============================================================================
// LsdEP<FT> — Edge Pattern detector
// ============================================================================

template <class FT>
void bind_lsd_ep(py::module_& m, const std::string& suffix) {
  using Det = LsdEP<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdEP" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Edge pattern line segment detector" + suffix +
                         ".\n\n"
                         "Detects edge segments using directional patterns,\n"
                         "then splits and fits line segments.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'edge_min_pixels': Min edge segment pixels\n"
                         "    'split_error_distance': Split distance\n"
                         "    'split_min_length': Min pixels of a segment after a split\n"
                         "    'edge_pat_tol': Pattern tolerance\n"
                         "    'edge_max_gap': Maximum gap\n"
                         "    'edge_mag_mul': Magnitude multiplier\n"
                         "    'edge_mag_th': Magnitude threshold\n"
                         "    'line_flags': Flags (EP_USE_PRECISE_SPE)")
                            .c_str())
      .def(py::init<FT, FT, int, FT, int, int, int, float, float, int>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("min_pix") = 10, py::arg("dist") = static_cast<FT>(2),
           py::arg("min_len") = 5, py::arg("pat_tol") = 2, py::arg("max_gap") = 3, py::arg("mag_mul") = 3.0f,
           py::arg("mag_th") = 5.0f, py::arg("flags") = 0, "Construct EP detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>())
      .def(
          "segment_map",
          [](const Det& det) { return segmentMap(det.segments(), det.indexes(), det.edgeSource().gx().size()); },
          py::call_guard<py::gil_scoped_release>(),
          "Get a new int32 image holding at each pixel the index of its edge segment, and -1 outside every segment.")
      .def(
          "pattern_map",
          [](const Det& det) { return segmentMap(det.patterns(), det.indexes(), det.edgeSource().gx().size()); },
          py::call_guard<py::gil_scoped_release>(),
          "Get a new int32 image holding at each pixel the index of its pattern, and -1 outside every pattern.");
}

// ============================================================================
// LsdHoughP<FT> — Probabilistic Hough Transform
// ============================================================================

template <class FT>
void bind_lsd_houghp(py::module_& m, const std::string& suffix) {
  using Det = LsdHoughP<FT>;
  using Base = LsdBase<FT, Vec2>;
  const std::string cls = "LsdHoughP" + suffix;

  py::class_<Det, Base>(m, cls.c_str(),
                        ("Probabilistic Hough Transform line segment detector" + suffix +
                         ".\n\n"
                         "Wraps OpenCV's HoughLinesP with integrated gradient-based\n"
                         "edge detection and line segment output.\n\n"
                         "Parameters (via set_value):\n"
                         "    'nms_th_low': Lower gradient threshold\n"
                         "    'nms_th_high': Upper gradient threshold\n"
                         "    'hough_rho': Distance resolution (pixels)\n"
                         "    'hough_theta': Angle resolution (radians)\n"
                         "    'hough_vote_th': Min accumulator votes\n"
                         "    'edge_min_len': Min segment length\n"
                         "    'edge_max_gap': Max link gap")
                            .c_str())
      .def(py::init<FT, FT, double, double, int, double, double>(), py::arg("th_low") = static_cast<FT>(0.004),
           py::arg("th_high") = static_cast<FT>(0.012), py::arg("rho") = 1.5, py::arg("theta") = CV_PI / 180,
           py::arg("vote_threshold") = 150, py::arg("min_length") = 10.0, py::arg("max_gap") = 3.0,
           "Construct Probabilistic Hough detector with parameters.")
      .def("detect", static_cast<void (Det::*)(const cv::Mat&)>(&Det::detect), py::arg("image"),
           "Detect line segments in a grayscale image.", py::call_guard<py::gil_scoped_release>())
      .def("line_segments", &Det::lineSegments, py::return_value_policy::reference_internal)
      .def("lines", &Det::lines, py::return_value_policy::reference_internal)
      .def("image_data_descriptor", &Det::imageDataDescriptor, py::return_value_policy::reference_internal)
      .def("image_data", static_cast<const typename Base::ImageData& (Det::*)() const>(&Det::imageData),
           py::return_value_policy::reference_internal, py::call_guard<py::gil_scoped_release>());
}

// ============================================================================
// LsdED, LsdES and LsdHough, as the line analyzer has them
// ============================================================================

namespace {

/// @brief LsdEL with another way to link its edge pixels.
template <template <class, int> class LINKING>
using LsdELLinking =
    LsdEL<double,
          Vec2,
          Vec2i,
          EdgeSourceGRAD<DerivativeGradient<uchar, short, int, double, SobelDerivative, QuadraticMagnitude>,
                         NonMaximaSuppression<short, int, double>>,
          LINKING<int, NonMaximaSuppression<short, int, double>::NUM_DIR>>;

/// @brief Bind an edge linking detector with another linking than LsdEL's.
/// @tparam DET Detector type
/// @param m The pybind11 module
/// @param name Python class name
/// @param linking How it links edge pixels, as a sentence
template <class DET>
void bind_edge_linking(py::module_& m, const char* name, const std::string& linking) {
  auto cls = bind_checked_detector<DET>(m, name,
                                        linking +
                                            "\n\n"
                                            "LsdEL with this way to link the edge pixels, double precision.\n\n"
                                            "Parameters (via set_value):\n"
                                            "    'nms_th_low': Lower gradient threshold\n"
                                            "    'nms_th_high': Upper gradient threshold\n"
                                            "    'edge_min_pixels': Min edge segment pixels\n"
                                            "    'split_error_distance': Split distance\n"
                                            "    'split_min_length': Min pixels of a segment after a split\n"
                                            "    'nfa_log_e': NFA acceptance threshold, -log10(epsilon)\n"
                                            "    'line_flags': Flags (EL_USE_NFA, EL_USE_PRECISE_SPE)");
  def_segment_map(cls);
}

}  // namespace

void bind_lsd_further(py::module_& m) {
  bind_edge_linking<LsdELLinking<EsdDrawing>>(m, "LsdED_f64", "Line segments of edges drawn from anchor pixels.");
  bind_edge_linking<LsdELLinking<EsdSimple>>(m, "LsdES_f64", "Line segments of edges linked by a simple search.");
  bind_checked_detector<LsdHough<double>>(m, "LsdHough_f64",
                                          "Line segments along the lines of a Hough transform, double precision.\n\n"
                                          "Parameters (via set_value):\n"
                                          "    'nms_th_low': Lower gradient threshold\n"
                                          "    'nms_th_high': Upper gradient threshold\n"
                                          "    'hough_rho': Distance resolution (pixels)\n"
                                          "    'hough_theta': Angle resolution (radians)\n"
                                          "    'hough_vote_th': Min accumulator votes\n"
                                          "    'edge_min_pix': Min pixels of a segment\n"
                                          "    'edge_max_gap': Max gap a segment bridges");
}

// ============================================================================
// Convenience preset binder
// ============================================================================

template <class FT>
void bind_lsd_preset(py::module_& m, const std::string& suffix) {
  bind_ld_base<FT>(m, suffix);
  bind_lsd_base<FT>(m, suffix);
  bind_lsd_cc<FT>(m, suffix);
  bind_lsd_cp<FT>(m, suffix);
  bind_lsd_burns<FT>(m, suffix);
  bind_lsd_fbw<FT>(m, suffix);
  bind_lsd_el<FT>(m, suffix);
  bind_lsd_ep<FT>(m, suffix);
  bind_lsd_houghp<FT>(m, suffix);
}

// ============================================================================
// Explicit template instantiations for supported presets
// ============================================================================

// Default: float — suffix ""
template void bind_ld_base<float>(py::module_&, const std::string&);
template void bind_lsd_base<float>(py::module_&, const std::string&);
template void bind_lsd_cc<float>(py::module_&, const std::string&);
template void bind_lsd_cp<float>(py::module_&, const std::string&);
template void bind_lsd_burns<float>(py::module_&, const std::string&);
template void bind_lsd_fbw<float>(py::module_&, const std::string&);
template void bind_lsd_el<float>(py::module_&, const std::string&);
template void bind_lsd_ep<float>(py::module_&, const std::string&);
template void bind_lsd_houghp<float>(py::module_&, const std::string&);
template void bind_lsd_preset<float>(py::module_&, const std::string&);

// Double (64-bit) — suffix "_f64"
template void bind_ld_base<double>(py::module_&, const std::string&);
template void bind_lsd_base<double>(py::module_&, const std::string&);
template void bind_lsd_cc<double>(py::module_&, const std::string&);
template void bind_lsd_cp<double>(py::module_&, const std::string&);
template void bind_lsd_burns<double>(py::module_&, const std::string&);
template void bind_lsd_fbw<double>(py::module_&, const std::string&);
template void bind_lsd_el<double>(py::module_&, const std::string&);
template void bind_lsd_ep<double>(py::module_&, const std::string&);
template void bind_lsd_houghp<double>(py::module_&, const std::string&);
template void bind_lsd_preset<double>(py::module_&, const std::string&);

}  // namespace python
}  // namespace lsfm
