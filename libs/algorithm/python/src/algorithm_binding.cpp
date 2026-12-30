/// @file algorithm_binding.cpp
/// @brief pybind11 bindings for the algorithm library.
///
/// Binds LineMerge, LineConnect, AccuracyMeasure, GroundTruthLoader,
/// search strategies, ParamOptimizer, PrecisionOptimize and the line
/// significance to Python.

#include "algorithm_binding.hpp"

#include <algorithm/accuracy_measure.hpp>
#include <algorithm/detector_profile.hpp>
#include <algorithm/ground_truth.hpp>
#include <algorithm/ground_truth_match.hpp>
#include <algorithm/image_analyzer.hpp>
#include <algorithm/line_connect.hpp>
#include <algorithm/line_continuity.hpp>
#include <algorithm/line_merge.hpp>
#include <algorithm/line_nfa.hpp>
#include <algorithm/param_search.hpp>
#include <algorithm/precision_optimize.hpp>
#include <algorithm/preset_store.hpp>
#include <algorithm/search_strategy.hpp>
#include <cvnp/cvnp.h>
#include <pybind11/functional.h>
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// Helper: Convert ParamConfig (C++) <-> list[dict] (Python)
// ============================================================================

/// @brief Convert C++ ParamConfig to Python list of dicts.
static py::list param_config_to_python(const ParamConfig& config) {
  py::list result;
  for (const auto& nv : config) {
    py::dict d;
    d["name"] = nv.name;
    switch (nv.value.type()) {
      case Value::INT:
        d["value"] = nv.value.getInt();
        break;
      case Value::BOOL:
        d["value"] = nv.value.getBool();
        break;
      case Value::STRING:
        d["value"] = nv.value.getString();
        break;
      default:
        d["value"] = nv.value.getDouble();
        break;
    }
    result.append(d);
  }
  return result;
}

/// @brief Convert a Python list of {'name', 'value'} dicts to a C++ ParamConfig.
/// @throws py::key_error If a dict lacks one of the two keys.
/// @throws py::type_error If a value is no bool, int, float or str.
static ParamConfig param_config_from_python(const std::vector<py::dict>& params) {
  ParamConfig config;
  config.reserve(params.size());
  for (const auto& param : params) {
    const auto name = param["name"].cast<std::string>();
    const py::object value = param["value"];
    // bool comes before int, because a Python bool is an int too
    if (py::isinstance<py::bool_>(value))
      config.emplace_back(name, Value(value.cast<bool>()));
    else if (py::isinstance<py::int_>(value))
      config.emplace_back(name, Value(value.cast<int>()));
    else if (py::isinstance<py::float_>(value))
      config.emplace_back(name, Value(value.cast<double>()));
    else if (py::isinstance<py::str>(value))
      config.emplace_back(name, Value(value.cast<std::string>()));
    else
      throw py::type_error("the value of " + name + " is no bool, int, float or str");
  }
  return config;
}

// ============================================================================
// Helpers: line segments on NumPy arrays
// ============================================================================

/// @brief A NumPy array of doubles in row order; other numbers are converted.
using DoubleArray = py::array_t<double, py::array::c_style | py::array::forcecast>;

/// @brief Check the shape (n, columns) of an array and that its values are finite.
static void check_rows(const DoubleArray& rows, py::ssize_t columns, const char* name) {
  if (rows.ndim() != 2 || rows.shape(1) != columns) {
    throw py::value_error(std::string(name) + " must have the shape (n, " + std::to_string(columns) + ")");
  }
  if (rows.shape(0) > std::numeric_limits<std::int32_t>::max()) {
    throw py::value_error(std::string(name) + " has too many rows");
  }
  const double* values = rows.data();
  for (py::ssize_t i = 0; i < rows.size(); ++i) {
    if (!std::isfinite(values[i])) throw py::value_error(std::string(name) + " holds a value that is not finite");
  }
}

/// @brief A ground truth line from x1, y1, x2, y2.
static LineSegment2d truth_segment(const double* row) {
  if (std::hypot(row[2] - row[0], row[3] - row[1]) < std::numeric_limits<double>::epsilon()) {
    throw py::value_error("a ground truth line has no length");
  }
  return LineSegment2d(cv::Point2d(row[0], row[1]), cv::Point2d(row[2], row[3]));
}

/// @brief A detected line from x1, y1, x2, y2, normal_x, normal_y; the normal gives its angle.
static LineSegment2d line_segment(const double* row) {
  const double norm = std::hypot(row[4], row[5]);
  if (!(norm > 1e-9) || !std::isfinite(norm)) throw py::value_error("a line has no normal");
  return LineSegment2d(row[4] / norm, row[5] / norm, row[0], row[1], row[0], row[1], row[2], row[3]);
}

/// @brief Ground truth lines from an (n, 4) array.
static std::vector<LineSegment2d> truth_segments(const DoubleArray& rows) {
  check_rows(rows, 4, "truth");
  std::vector<LineSegment2d> result;
  result.reserve(static_cast<std::size_t>(rows.shape(0)));
  for (py::ssize_t i = 0; i < rows.shape(0); ++i) result.push_back(truth_segment(rows.data() + 4 * i));
  return result;
}

/// @brief Detected lines from an (m, 6) array.
static std::vector<LineSegment2d> line_segments(const DoubleArray& rows) {
  check_rows(rows, 6, "lines");
  std::vector<LineSegment2d> result;
  result.reserve(static_cast<std::size_t>(rows.shape(0)));
  for (py::ssize_t i = 0; i < rows.shape(0); ++i) result.push_back(line_segment(rows.data() + 6 * i));
  return result;
}

/// @brief Detected lines of an (m, 6) array in the precision of a measure.
template <class FT>
static std::vector<LineSegment<FT, Vec2>> measured_lines(const DoubleArray& rows) {
  const auto lines = line_segments(rows);
  return std::vector<LineSegment<FT, Vec2>>(lines.begin(), lines.end());
}

/// @brief Ground truth lines of an (n, 4) array in the precision of a measure.
template <class FT>
static std::vector<LineSegment<FT, Vec2>> measured_truth(const DoubleArray& rows) {
  const auto truth = truth_segments(rows);
  return std::vector<LineSegment<FT, Vec2>>(truth.begin(), truth.end());
}

/// @brief Index pairs as a (k, 2) int32 array.
static py::array_t<std::int32_t> index_pairs(const std::vector<std::pair<std::size_t, std::size_t>>& pairs) {
  py::array_t<std::int32_t> result({static_cast<py::ssize_t>(pairs.size()), py::ssize_t{2}});
  auto rows = result.mutable_unchecked<2>();
  py::ssize_t row = 0;
  for (const auto& [first, second] : pairs) {
    rows(row, 0) = static_cast<std::int32_t>(first);
    rows(row, 1) = static_cast<std::int32_t>(second);
    ++row;
  }
  return result;
}

/// @brief Write error, angle_diff, length_diff, dist_start and dist_end of a comparison.
static void write_values(const GroundTruthComparison& values, double* row) {
  row[0] = values.error;
  row[1] = values.angle_diff;
  row[2] = values.length_diff;
  row[3] = values.dist_start;
  row[4] = values.dist_end;
}

// ============================================================================
// LineMerge binding
// ============================================================================

template <class FT>
void bind_line_merge(py::module_& m, const std::string& suffix) {
  using LM = LineMerge<FT>;
  using LST = LineSegment<FT, Vec2>;
  const std::string cls = "LineMerge" + suffix;

  py::class_<LM>(m, cls.c_str(),
                 ("Merge collinear or near-collinear line segments" + suffix +
                  ".\n\n"
                  "Two segments are merge candidates when their endpoint distance,\n"
                  "angle difference, perpendicular distance, and parallel gap are\n"
                  "all below the configured thresholds.")
                     .c_str())
      .def(py::init<>(), "Construct with default parameters.")
      .def(py::init<FT, FT, FT, FT, MergeType>(), py::arg("max_dist") = FT(20), py::arg("angle_error") = FT(5),
           py::arg("distance_error") = FT(3), py::arg("parallel_error") = FT(10),
           py::arg("merge_type") = MergeType::STANDARD, "Construct with explicit parameters.")
      .def(
          "merge_lines",
          [](const LM& self, const std::vector<LST>& input) {
            std::vector<LST> output;
            self.merge_lines(input, output);
            return output;
          },
          py::arg("input"),
          "Merge collinear segments.\n\n"
          "Args:\n"
          "    input: Input line segments.\n\n"
          "Returns:\n"
          "    List of merged line segments.")
      .def("__repr__", [cls](const LM&) { return "<" + cls + ">"; });
}

// ============================================================================
// LineConnect binding
// ============================================================================

template <class FT>
void bind_line_connect(py::module_& m, const std::string& suffix) {
  using LC = LineConnect<FT>;
  using LST = LineSegment<FT, Vec2>;
  const std::string cls = "LineConnect" + suffix;

  py::class_<LC>(m, cls.c_str(),
                 ("Connect segments of one line using gradient magnitude" + suffix +
                  ".\n\n"
                  "Connects two segments that lie on one line, whose nearest endpoints\n"
                  "are close and have a strong gradient response between them.")
                     .c_str())
      .def(py::init<>(), "Construct with default parameters.")
      .def(py::init<FT, FT, FT, FT, FT>(), py::arg("max_radius") = FT(15), py::arg("accuracy") = FT(2),
           py::arg("threshold") = FT(10), py::arg("max_angle") = FT(0), py::arg("max_distance") = FT(2),
           "Construct with explicit parameters.\n\n"
           "Args:\n"
           "    max_radius: Maximum endpoint distance for connection candidates.\n"
           "    accuracy: Sampling step along the connecting path.\n"
           "    threshold: Minimum average gradient magnitude for connection.\n"
           "    max_angle: Maximum angle difference in degrees (0 = disabled).\n"
           "    max_distance: Largest distance of an endpoint from the joined line.")
      .def(
          "connect_lines",
          [](const LC& self, const std::vector<LST>& input, const cv::Mat& magnitude) {
            std::vector<LST> output;
            self.connect_lines(input, output, magnitude);
            return output;
          },
          py::arg("input"), py::arg("magnitude"),
          "Connect segments using gradient magnitude map.\n\n"
          "Args:\n"
          "    input: Input line segments.\n"
          "    magnitude: Gradient magnitude image (float32/float64).\n\n"
          "Returns:\n"
          "    List of connected line segments.")
      .def("__repr__", [cls](const LC&) { return "<" + cls + ">"; });
}

// ============================================================================
// AccuracyMeasure binding
// ============================================================================

template <class FT>
void bind_accuracy_measure(py::module_& m, const std::string& suffix) {
  using AM = AccuracyMeasure<FT>;
  using LST = LineSegment<FT, Vec2>;
  const std::string cls = "AccuracyMeasure" + suffix;

  py::class_<AM> accuracy(m, cls.c_str(),
                          ("Accuracy metrics for line segment detection" + suffix +
                           ".\n\n"
                           "Matches detected segments to ground truth using endpoint\n"
                           "distance and computes precision, recall, F1, and sAP.")
                              .c_str());
  accuracy.def(py::init<double>(), py::arg("threshold") = 5.0, "Construct with matching threshold in pixels.")
      .def_property("threshold", &AM::threshold, &AM::set_threshold, "Matching threshold in pixels.")
      .def(
          "evaluate",
          [](const AM& self, const std::vector<LST>& detected, const std::vector<LST>& ground_truth) {
            return self.evaluate(detected, ground_truth);
          },
          py::arg("detected"), py::arg("ground_truth"),
          "Evaluate detected vs ground truth.\n\n"
          "Returns:\n"
          "    AccuracyResult with precision, recall, F1.")
      .def(
          "structural_ap",
          [](const AM& self, const std::vector<LST>& detected, const std::vector<LST>& ground_truth,
             const std::vector<double>& thresholds) { return self.structural_ap(detected, ground_truth, thresholds); },
          py::arg("detected"), py::arg("ground_truth"), py::arg("thresholds") = std::vector<double>{5, 10, 15},
          "Compute structural AP averaging F1 across thresholds.")
      .def("__repr__",
           [cls](const AM& self) { return "<" + cls + "(threshold=" + std::to_string(self.threshold()) + ")>"; });

  // The array methods take the double precision of the analyzer's rows.
  if constexpr (std::is_same_v<FT, double>) {
    accuracy
        .def(
            "match_rows",
            [](const AM& self, const DoubleArray& lines, const DoubleArray& truth) {
              const auto detected = measured_lines<FT>(lines);
              const auto ground_truth = measured_truth<FT>(truth);
              std::vector<std::pair<std::size_t, std::size_t>> pairs;
              {
                py::gil_scoped_release release;
                pairs = self.match(detected, ground_truth);
              }
              return index_pairs(pairs);
            },
            py::arg("lines"), py::arg("truth"),
            "Name the pairs evaluate_rows counts.\n\n"
            "Args:\n"
            "    lines: (m, 6) rows x1, y1, x2, y2, normal_x, normal_y.\n"
            "    truth: (n, 4) rows x1, y1, x2, y2.\n\n"
            "Returns:\n"
            "    (k, 2) int32 array of line and truth indices, the nearest pair first.")
        .def(
            "evaluate_rows",
            [](const AM& self, const DoubleArray& lines, const DoubleArray& truth) {
              const auto detected = measured_lines<FT>(lines);
              const auto ground_truth = measured_truth<FT>(truth);
              py::gil_scoped_release release;
              return self.evaluate(detected, ground_truth);
            },
            py::arg("lines"), py::arg("truth"), "evaluate on (m, 6) line rows and (n, 4) truth rows.")
        .def(
            "structural_ap_rows",
            [](const AM& self, const DoubleArray& lines, const DoubleArray& truth,
               const std::vector<double>& thresholds) {
              const auto detected = measured_lines<FT>(lines);
              const auto ground_truth = measured_truth<FT>(truth);
              py::gil_scoped_release release;
              return self.structural_ap(detected, ground_truth, thresholds);
            },
            py::arg("lines"), py::arg("truth"), py::arg("thresholds") = std::vector<double>{5, 10, 15},
            "structural_ap on (m, 6) line rows and (n, 4) truth rows.");
    m.attr("AccuracyMeasure_f64") = accuracy;
  }

  using CM = CoverageMeasure<FT>;
  const std::string coverage_cls = "CoverageMeasure" + suffix;
  py::class_<CM>(m, coverage_cls.c_str(),
                 ("Comparison of detected segments with ground truth by length" + suffix +
                  ".\n\n"
                  "A piece of a segment is covered if a segment of the other set runs\n"
                  "beside it. Needs ground truth that marks every line.")
                     .c_str())
      .def(py::init<double, double>(), py::arg("max_distance") = 2.0, py::arg("max_angle") = 10.0,
           "Construct with the largest distance in pixels and the largest angle in degrees.")
      .def_property_readonly("max_distance", &CM::max_distance, "Largest distance of a match in pixels.")
      .def_property_readonly("max_angle", &CM::max_angle, "Largest angle of a match in degrees.")
      .def("evaluate", &CM::evaluate, py::arg("detected"), py::arg("ground_truth"),
           "Compare detected segments with ground truth.\n\n"
           "Returns:\n"
           "    CoverageResult with precision, recall, F1 and the lengths in pixels.")
      .def("__repr__", [coverage_cls](const CM& self) {
        return "<" + coverage_cls + "(max_distance=" + std::to_string(self.max_distance()) +
               ", max_angle=" + std::to_string(self.max_angle()) + ")>";
      });
}

// ============================================================================
// GroundTruth binding
// ============================================================================

void bind_ground_truth(py::module_& m) {
  py::class_<GroundTruthEntry>(m, "GroundTruthEntry",
                               "Ground truth entry for one image.\n\n"
                               "Contains image name and ground truth line segments.")
      .def(py::init<>())
      .def_readwrite("image_name", &GroundTruthEntry::image_name, "Image file name.")
      .def_readwrite("segments", &GroundTruthEntry::segments, "List of ground truth LineSegment instances.")
      .def("__repr__", [](const GroundTruthEntry& e) {
        return "<GroundTruthEntry('" + e.image_name + "', " + std::to_string(e.segments.size()) + " segments)>";
      });

  py::class_<GroundTruthLoader>(m, "GroundTruthLoader", "Load/save ground truth annotations in CSV format.")
      .def_static("load_csv", &GroundTruthLoader::load_csv, py::arg("csv_path"),
                  "Load ground truth from CSV file.\n\n"
                  "CSV format: image_name,x1,y1,x2,y2\n\n"
                  "Returns:\n"
                  "    List of GroundTruthEntry objects.")
      .def_static("save_csv", &GroundTruthLoader::save_csv, py::arg("csv_path"), py::arg("entries"),
                  "Save ground truth entries to CSV file.")
      .def_static("make_entry", &GroundTruthLoader::make_entry, py::arg("image_name"), py::arg("segments"),
                  "Create a GroundTruthEntry from image name and segments.");

  py::class_<NormalizedGroundTruth>(m, "NormalizedGroundTruth",
                                    "How normalized ground truth coordinates map onto an image.")
      .def(py::init([](double image_width, double image_height, double reduced_scale, double offset) {
             return NormalizedGroundTruth{image_width, image_height, reduced_scale, offset};
           }),
           py::arg("image_width") = 16384.0, py::arg("image_height") = 16384.0, py::arg("reduced_scale") = 16.0,
           py::arg("offset") = 0.5)
      .def_readwrite("image_width", &NormalizedGroundTruth::image_width, "Width of the large image.")
      .def_readwrite("image_height", &NormalizedGroundTruth::image_height, "Height of the large image.")
      .def_readwrite("reduced_scale", &NormalizedGroundTruth::reduced_scale, "Reduction factor, above 0.")
      .def_readwrite("offset", &NormalizedGroundTruth::offset, "Shift in pixels of the large image.");

  m.def(
      "parse_ground_truth",
      [](const py::object& data, const std::optional<NormalizedGroundTruth>& normalized, int rows) {
        // Only immutable objects, so the text stays in place while other threads run.
        const char* bytes = nullptr;
        py::ssize_t size = 0;
        if (py::isinstance<py::bytes>(data)) {
          char* buffer = nullptr;
          if (PyBytes_AsStringAndSize(data.ptr(), &buffer, &size) != 0) throw py::error_already_set();
          bytes = buffer;
        } else if (py::isinstance<py::str>(data)) {
          bytes = PyUnicode_AsUTF8AndSize(data.ptr(), &size);
          if (bytes == nullptr) throw py::error_already_set();
        } else {
          throw py::type_error("data must be bytes or str");
        }
        const std::string_view text(bytes, static_cast<std::size_t>(size));
        std::vector<GroundTruthEntry> entries;
        {
          py::gil_scoped_release release;
          entries = normalized ? GroundTruthLoader::parse(text, *normalized, rows) : GroundTruthLoader::parse(text);
        }

        py::dict result;
        for (const auto& entry : entries) {
          py::array_t<double> lines({static_cast<py::ssize_t>(entry.segments.size()), py::ssize_t{4}});
          double* row = lines.mutable_data();
          for (const auto& segment : entry.segments) {
            const auto start = segment.startPoint();
            const auto end = segment.endPoint();
            row[0] = getX(start);
            row[1] = getY(start);
            row[2] = getX(end);
            row[3] = getY(end);
            row += 4;
          }
          result[py::str(entry.image_name)] = std::move(lines);
        }
        return result;
      },
      py::arg("data"), py::arg("normalized") = py::none(), py::arg("rows") = 0,
      "Read ground truth text strictly and within bounds.\n\n"
      "Args:\n"
      "    data: The whole file as bytes or str, never a path.\n"
      "    normalized: NormalizedGroundTruth for normalized coordinates, else None.\n"
      "    rows: Height of the image, needed with normalized.\n\n"
      "Returns:\n"
      "    Dict of image name to an (n, 4) array x1, y1, x2, y2, in order of\n"
      "    appearance; a file without names has the name ''.\n\n"
      "Raises:\n"
      "    ValueError: With the line number, if the file is refused.");

  m.def(
      "match_ground_truth",
      [](const DoubleArray& truth, const DoubleArray& lines, std::optional<double> max_distance,
         std::optional<double> max_angle, std::optional<double> max_error, std::optional<std::size_t> max_matches) {
        const auto ground_truth = truth_segments(truth);
        const auto detected = line_segments(lines);
        const GroundTruthCriteria criteria{max_distance, max_angle, max_error};
        std::vector<GroundTruthMatch> matches;
        {
          py::gil_scoped_release release;
          matches = match_ground_truth(ground_truth, detected, criteria,
                                       max_matches.value_or(std::numeric_limits<std::size_t>::max()));
        }

        const auto count = static_cast<py::ssize_t>(matches.size());
        py::array_t<std::int32_t> pairs({count, py::ssize_t{2}});
        py::array_t<double> values({count, py::ssize_t{5}});
        std::int32_t* pair = pairs.mutable_data();
        double* value = values.mutable_data();
        for (const auto& match : matches) {
          pair[0] = static_cast<std::int32_t>(match.truth);
          pair[1] = static_cast<std::int32_t>(match.line);
          write_values(match.values, value);
          pair += 2;
          value += 5;
        }
        return py::make_tuple(pairs, values);
      },
      py::arg("truth"), py::arg("lines"), py::arg("max_distance") = 1.5, py::arg("max_angle") = 4.0,
      py::arg("max_error") = 1.0, py::arg("max_matches") = py::none(),
      "Find for every ground truth line all lines that pass the set checks.\n\n"
      "Args:\n"
      "    truth: (n, 4) rows x1, y1, x2, y2.\n"
      "    lines: (m, 6) rows x1, y1, x2, y2, normal_x, normal_y.\n"
      "    max_distance, max_angle, max_error: Checks in pixels, degrees and\n"
      "        pixels; None leaves one out.\n"
      "    max_matches: Largest number of matches.\n\n"
      "Returns:\n"
      "    (pairs, values): (k, 2) int32 truth and line indices, and (k, 5)\n"
      "    float64 error, angle_diff, length_diff, dist_start, dist_end.\n\n"
      "Raises:\n"
      "    ValueError: For a bad array or more than max_matches matches.");

  m.def(
      "compare_to_truth",
      [](const DoubleArray& truth, const DoubleArray& line) {
        if (truth.ndim() != 1 || truth.size() != 4 || line.ndim() != 1 || line.size() != 6) {
          throw py::value_error("truth must hold 4 values and line 6");
        }
        for (const auto* values : {&truth, &line}) {
          for (py::ssize_t i = 0; i < values->size(); ++i) {
            if (!std::isfinite(values->data()[i])) throw py::value_error("a value is not finite");
          }
        }
        py::array_t<double> result(py::ssize_t{5});
        write_values(compare_to_truth(truth_segment(truth.data()), line_segment(line.data())), result.mutable_data());
        return result;
      },
      py::arg("truth"), py::arg("line"),
      "Compare one line (6 values) with one ground truth line (4 values).\n\n"
      "Returns:\n"
      "    error, angle_diff, length_diff and the signed dist_start and dist_end.");
}

// ============================================================================
// SearchStrategy binding
// ============================================================================

void bind_search_strategy(py::module_& m) {
  // AccuracyResult (bound once, used by all AccuracyMeasure variants)
  py::class_<AccuracyResult>(m, "AccuracyResult",
                             "Result of accuracy evaluation.\n\n"
                             "Contains precision, recall, F1, and match counts.")
      .def(py::init<>())
      .def_readwrite("precision", &AccuracyResult::precision, "Precision score.")
      .def_readwrite("recall", &AccuracyResult::recall, "Recall score.")
      .def_readwrite("f1", &AccuracyResult::f1, "F1 score.")
      .def_readwrite("true_positives", &AccuracyResult::true_positives)
      .def_readwrite("false_positives", &AccuracyResult::false_positives)
      .def_readwrite("false_negatives", &AccuracyResult::false_negatives)
      .def("__repr__", [](const AccuracyResult& r) {
        std::ostringstream os;
        os << "AccuracyResult(precision=" << r.precision << ", recall=" << r.recall << ", f1=" << r.f1
           << ", tp=" << r.true_positives << ", fp=" << r.false_positives << ", fn=" << r.false_negatives << ")";
        return os.str();
      });

  // CoverageResult (bound once, used by all CoverageMeasure variants)
  py::class_<CoverageResult>(m, "CoverageResult",
                             "Result of a comparison by length.\n\n"
                             "Contains precision, recall, F1, and the lengths in pixels.")
      .def(py::init<>())
      .def_readwrite("precision", &CoverageResult::precision, "Share of the detected length on ground truth.")
      .def_readwrite("recall", &CoverageResult::recall, "Share of the ground truth length that is detected.")
      .def_readwrite("f1", &CoverageResult::f1, "F1 score.")
      .def_readwrite("detected_length", &CoverageResult::detected_length)
      .def_readwrite("detected_covered", &CoverageResult::detected_covered)
      .def_readwrite("truth_length", &CoverageResult::truth_length)
      .def_readwrite("truth_covered", &CoverageResult::truth_covered)
      .def("__repr__", [](const CoverageResult& r) {
        std::ostringstream os;
        os << "CoverageResult(precision=" << r.precision << ", recall=" << r.recall << ", f1=" << r.f1 << ")";
        return os.str();
      });

  // ParamRange
  py::class_<ParamRange>(m, "ParamRange", "Defines a parameter's search range.")
      .def(py::init<const std::string&, double, double, double>(), py::arg("name"), py::arg("min_val"),
           py::arg("max_val"), py::arg("step") = 1.0, "Construct a floating-point parameter range.")
      .def_static("make_int", &ParamRange::make_int, py::arg("name"), py::arg("min_val"), py::arg("max_val"),
                  py::arg("step") = 1, "Create an integer parameter range.")
      .def_static("make_bool", &ParamRange::make_bool, py::arg("name"), "Create a boolean parameter range.")
      .def_readwrite("name", &ParamRange::name)
      .def_readwrite("min_val", &ParamRange::min_val)
      .def_readwrite("max_val", &ParamRange::max_val)
      .def_readwrite("step", &ParamRange::step)
      .def("__repr__", [](const ParamRange& r) {
        std::ostringstream os;
        os << "ParamRange('" << r.name << "', " << r.min_val << ", " << r.max_val << ", step=" << r.step << ")";
        return os.str();
      });

  // MergeType enum
  py::enum_<MergeType>(m, "MergeType", "Merge strategy for LineMerge.")
      .value("STANDARD", MergeType::STANDARD, "Use furthest endpoints.")
      .value("AVG", MergeType::AVG, "Average endpoint positions.");

  // OptimMetric enum
  py::enum_<OptimMetric>(m, "OptimMetric", "Optimization metric for ParamOptimizer.")
      .value("F1", OptimMetric::F1, "F1 score (harmonic mean of precision/recall).")
      .value("PRECISION", OptimMetric::PRECISION, "Precision only.")
      .value("RECALL", OptimMetric::RECALL, "Recall only.");

  // OptimMeasure enum
  py::enum_<OptimMeasure>(m, "OptimMeasure", "How ParamOptimizer compares detections with ground truth.")
      .value("ENDPOINTS", OptimMeasure::ENDPOINTS, "AccuracyMeasure: whole segments, by their endpoints.")
      .value("COVERAGE", OptimMeasure::COVERAGE, "CoverageMeasure: the shared length.");

  // SearchStrategy base class (abstract — not directly constructible)
  // The py::class_ registers the type with the module; nothing else names it.
  py::class_<SearchStrategy>(m, "SearchStrategy",  // NOLINT(bugprone-unused-raii)
                             "Abstract base class for search strategies.");

  // GridSearchStrategy
  py::class_<GridSearchStrategy, SearchStrategy>(m, "GridSearchStrategy",
                                                 "Grid search: exhaustive Cartesian product of parameter values.")
      .def(py::init<>(), "Construct grid search strategy.")
      .def(
          "generate",
          [](GridSearchStrategy& self, const SearchSpace& space) {
            auto configs = self.generate(space);
            py::list result;
            for (const auto& config : configs) {
              result.append(param_config_to_python(config));
            }
            return result;
          },
          py::arg("space"),
          "Generate all parameter configurations.\n\n"
          "Returns:\n"
          "    List of configurations, each a list of {'name': str, 'value': ...} dicts.")
      .def("__repr__", [](const GridSearchStrategy&) { return "<GridSearchStrategy>"; });

  // RandomSearchStrategy
  py::class_<RandomSearchStrategy, SearchStrategy>(m, "RandomSearchStrategy",
                                                   "Random search: uniform random sampling of parameter space.")
      .def(py::init<int, unsigned int>(), py::arg("num_samples") = 100, py::arg("seed") = 42,
           "Construct random search strategy.\n\n"
           "Args:\n"
           "    num_samples: Number of random configurations to generate.\n"
           "    seed: Random seed for reproducibility.")
      .def(
          "generate",
          [](RandomSearchStrategy& self, const SearchSpace& space) {
            auto configs = self.generate(space);
            py::list result;
            for (const auto& config : configs) {
              result.append(param_config_to_python(config));
            }
            return result;
          },
          py::arg("space"), "Generate random parameter configurations.")
      .def("__repr__", [](const RandomSearchStrategy& s) {
        return "<RandomSearchStrategy(n=" + std::to_string(s.n_samples()) + ")>";
      });
}

// ============================================================================
// ParamOptimizer binding
// ============================================================================

void bind_param_optimizer(py::module_& m) {
  using LST = LineSegment<double, Vec2>;

  // EvalResult — params converted to Python dicts
  py::class_<EvalResult>(m, "EvalResult", "Result of evaluating one parameter configuration.")
      .def(py::init<>())
      .def_property_readonly(
          "params", [](const EvalResult& r) { return param_config_to_python(r.params); },
          "Parameter configuration as list of dicts.")
      .def_readwrite("accuracy", &EvalResult::accuracy)
      .def_readwrite("score", &EvalResult::score)
      .def_readwrite("mean_detections", &EvalResult::mean_detections, "Mean number of segments per image.")
      .def("__repr__", [](const EvalResult& r) { return "<EvalResult(score=" + std::to_string(r.score) + ")>"; });

  // SearchResult — best_params converted to Python dicts
  py::class_<SearchResult>(m, "SearchResult", "Result of a parameter optimization run.")
      .def(py::init<>())
      .def_property_readonly(
          "best_params", [](const SearchResult& r) { return param_config_to_python(r.best_params); },
          "Best parameters as list of dicts.")
      .def_readwrite("best_score", &SearchResult::best_score)
      .def_readwrite("total_configs", &SearchResult::total_configs)
      .def_readwrite("all_results", &SearchResult::all_results)
      .def("top_n", &SearchResult::top_n, py::arg("n") = 10, "Get top N results sorted by score descending.")
      .def("__repr__", [](const SearchResult& r) {
        return "<SearchResult(best_score=" + std::to_string(r.best_score) +
               ", total=" + std::to_string(r.total_configs) + ")>";
      });

  // ParamOptimizer — detect_fn receives Python dicts for params
  py::class_<ParamOptimizer>(m, "ParamOptimizer",
                             "Parameter optimizer for line segment detection.\n\n"
                             "Evaluates detection functions across a parameter search\n"
                             "space using accuracy metrics (F1, precision, recall).")
      .def(py::init<OptimMetric, double, bool>(), py::arg("metric") = OptimMetric::F1, py::arg("match_threshold") = 5.0,
           py::arg("verbose") = false,
           "Construct parameter optimizer.\n\n"
           "Args:\n"
           "    metric: Optimization metric (F1, PRECISION, RECALL).\n"
           "    match_threshold: Endpoint distance threshold for matching.\n"
           "    verbose: Enable verbose output.")
      .def_property("measure", &ParamOptimizer::measure, &ParamOptimizer::set_measure,
                    "How detections are compared with the ground truth (OptimMeasure).")
      .def(
          "optimize",
          [](ParamOptimizer& self, SearchStrategy& strategy, const SearchSpace& space,
             const std::vector<std::pair<std::string, cv::Mat>>& images,
             const std::vector<GroundTruthEntry>& ground_truth, const py::function& py_detect_fn,
             const py::object& py_progress) {
            // Wrap detect_fn: convert C++ ParamConfig to Python dicts
            auto detect_fn = [&py_detect_fn](const cv::Mat& src, const ParamConfig& params) {
              py::gil_scoped_acquire gil;
              py::list py_params = param_config_to_python(params);
              py::object result = py_detect_fn(src, py_params);
              return result.cast<std::vector<LST>>();
            };

            ProgressCallback cb = nullptr;
            if (!py_progress.is_none()) {
              auto progress_fn = py_progress.cast<std::function<bool(int, int, double)>>();
              cb = [progress_fn](int step, int total, double score) -> bool {
                py::gil_scoped_acquire gil;
                return progress_fn(step, total, score);
              };
            }
            {
              py::gil_scoped_release release;
              return self.optimize(strategy, space, images, ground_truth, detect_fn, cb);
            }
          },
          py::arg("strategy"), py::arg("space"), py::arg("images"), py::arg("ground_truth"), py::arg("detect_fn"),
          py::arg("progress") = py::none(),
          "Run parameter optimization.\n\n"
          "Args:\n"
          "    strategy: Search strategy (GridSearchStrategy or RandomSearchStrategy).\n"
          "    space: List of ParamRange defining the search space.\n"
          "    images: List of (name, image) tuples.\n"
          "    ground_truth: List of GroundTruthEntry objects.\n"
          "    detect_fn: Detection function (image, params) -> list[LineSegment].\n"
          "        params is a list of {'name': str, 'value': float/int/bool} dicts.\n"
          "    progress: Optional callback (step, total, score) -> bool.\n\n"
          "Returns:\n"
          "    SearchResult with best parameters and scores.")
      .def("__repr__", [](const ParamOptimizer&) { return "<ParamOptimizer>"; });
}

// ============================================================================
// ImageAnalyzer binding
// ============================================================================

void bind_image_analyzer(py::module_& m) {
  // ImageProperties
  py::class_<ImageProperties>(m, "ImageProperties",
                              "Measured image properties, each normalized to [0, 1].\n\n"
                              "Attributes:\n"
                              "    contrast: Normalized intensity standard deviation.\n"
                              "    noise_level: Robust noise estimate (MAD of Laplacian).\n"
                              "    edge_density: Fraction of strong-gradient pixels.\n"
                              "    dynamic_range: Percentile spread (5th-95th).")
      .def(py::init<>())
      .def_readwrite("contrast", &ImageProperties::contrast, "Contrast in [0, 1].")
      .def_readwrite("noise_level", &ImageProperties::noise_level, "Noise level in [0, 1].")
      .def_readwrite("edge_density", &ImageProperties::edge_density, "Edge density in [0, 1].")
      .def_readwrite("dynamic_range", &ImageProperties::dynamic_range, "Dynamic range in [0, 1].")
      .def("suggest_profile", &ImageProperties::suggest_profile,
           "Suggest DetectorProfile knob values based on these properties.\n\n"
           "Returns:\n"
           "    ProfileHints with suggested knob values and adaptive factors.")
      .def("__repr__", [](const ImageProperties& p) {
        std::ostringstream os;
        os << "ImageProperties(contrast=" << p.contrast << ", noise=" << p.noise_level << ", edges=" << p.edge_density
           << ", range=" << p.dynamic_range << ")";
        return os.str();
      });

  // ProfileHints
  py::class_<ProfileHints>(m, "ProfileHints",
                           "Suggested knob values and adaptive scaling factors.\n\n"
                           "Knobs are in [0, 100] percent. The contrast factor is in [0.1, 2.0],\n"
                           "the noise factor in [0.5, 2.0].")
      .def(py::init<>())
      .def_readwrite("detail", &ProfileHints::detail, "Detail level [0, 100].")
      .def_readwrite("gap_tolerance", &ProfileHints::gap_tolerance, "Gap tolerance [0, 100].")
      .def_readwrite("min_length", &ProfileHints::min_length, "Minimum length [0, 100].")
      .def_readwrite("precision", &ProfileHints::precision, "Precision [0, 100].")
      .def_readwrite("contrast_factor", &ProfileHints::contrast_factor, "Contrast scaling factor [0.1, 2.0].")
      .def_readwrite("noise_factor", &ProfileHints::noise_factor, "Noise scaling factor [0.5, 2.0].")
      .def("clamp", &ProfileHints::clamp, "Clamp all values to valid ranges.")
      .def("__repr__", [](const ProfileHints& h) {
        std::ostringstream os;
        os << "ProfileHints(detail=" << h.detail << ", gap=" << h.gap_tolerance << ", len=" << h.min_length
           << ", prec=" << h.precision << ")";
        return os.str();
      });

  // ImageAnalyzer
  py::class_<ImageAnalyzer>(m, "ImageAnalyzer",
                            "Analyze an image to extract contrast, noise, edge density,\n"
                            "and dynamic range properties.")
      .def_static("analyze", &ImageAnalyzer::analyze, py::arg("image"),
                  "Analyze a grayscale (or color) image.\n\n"
                  "Args:\n"
                  "    image: Input image (numpy array, single or 3-channel).\n\n"
                  "Returns:\n"
                  "    ImageProperties with all fields in [0, 1].");
}

// ============================================================================
// DetectorProfile binding
// ============================================================================

void bind_detector_profile(py::module_& m) {
  // DetectorId enum
  py::enum_<DetectorId>(m, "DetectorId", "Identifiers for supported LSD detectors.")
      .value("LSD_CC", DetectorId::LSD_CC, "Connected Components")
      .value("LSD_CP", DetectorId::LSD_CP, "Connected Components with Patterns")
      .value("LSD_BURNS", DetectorId::LSD_BURNS, "Burns")
      .value("LSD_FBW", DetectorId::LSD_FBW, "Fast Burns-Wassermann")
      .value("LSD_FGIOI", DetectorId::LSD_FGIOI, "Grompone von Gioi")
      .value("LSD_EDLZ", DetectorId::LSD_EDLZ, "EDLines")
      .value("LSD_EL", DetectorId::LSD_EL, "Edge Linking")
      .value("LSD_EP", DetectorId::LSD_EP, "Edge Patterns")
      .value("LSD_HOUGHP", DetectorId::LSD_HOUGHP, "Probabilistic Hough");

  // Free functions
  m.def("detector_id_to_name", &detector_id_to_name, py::arg("id"),
        "Convert DetectorId to human-readable name string.");
  m.def("detector_name_to_id", &detector_name_to_id, py::arg("name"),
        "Parse a detector name string to DetectorId (case-insensitive).");

  // DetectorProfile
  py::class_<DetectorProfile>(m, "DetectorProfile",
                              "Intuitive high-level parameter profile for LSD detectors.\n\n"
                              "Set 4 percentage knobs (0-100) and translate them to\n"
                              "concrete detector parameters. Supports adaptive scaling\n"
                              "from image analysis.")
      .def(py::init<double, double, double, double>(), py::arg("detail") = 50, py::arg("gap_tolerance") = 50,
           py::arg("min_length") = 50, py::arg("precision") = 50, "Construct with explicit knob values (0-100 each).")
      .def(py::init<const ProfileHints&>(), py::arg("hints"),
           "Construct from ProfileHints (includes adaptive factors).")
      // Static factories
      .def_static("from_image", &DetectorProfile::from_image, py::arg("image"),
                  "Create a profile by analyzing an image.\n\n"
                  "Runs ImageAnalyzer and uses suggest_profile() to derive both\n"
                  "knob values and adaptive scaling factors.\n\n"
                  "Args:\n"
                  "    image: Grayscale input image (numpy array).\n\n"
                  "Returns:\n"
                  "    DetectorProfile with image-adapted values.")
      .def_static("from_hints", &DetectorProfile::from_hints, py::arg("hints"),
                  "Create a profile from explicit ProfileHints.")
      .def_static("supported_detectors", &DetectorProfile::supported_detectors,
                  "Get list of all supported detector names.")
      // Properties
      .def_property("detail", &DetectorProfile::detail, &DetectorProfile::set_detail, "Detail level [0, 100].")
      .def_property("gap_tolerance", &DetectorProfile::gap_tolerance, &DetectorProfile::set_gap_tolerance,
                    "Gap tolerance [0, 100].")
      .def_property("min_length", &DetectorProfile::min_length, &DetectorProfile::set_min_length,
                    "Minimum length [0, 100].")
      .def_property("precision", &DetectorProfile::precision, &DetectorProfile::set_precision, "Precision [0, 100].")
      .def_property("contrast_factor", &DetectorProfile::contrast_factor, &DetectorProfile::set_contrast_factor,
                    "Contrast factor [0.1, 2.0].")
      .def_property("noise_factor", &DetectorProfile::noise_factor, &DetectorProfile::set_noise_factor,
                    "Noise factor [0.5, 2.0].")
      // Parameter generation
      .def(
          "to_params",
          [](const DetectorProfile& self, DetectorId id) { return param_config_to_python(self.to_params(id)); },
          py::arg("detector"),
          "Generate concrete parameters for a detector (by DetectorId).\n\n"
          "Returns:\n"
          "    List of {'name': str, 'value': ...} dicts.")
      .def(
          "to_params_by_name",
          [](const DetectorProfile& self, const std::string& name) {
            return param_config_to_python(self.to_params(name));
          },
          py::arg("detector_name"), "Generate concrete parameters by detector name (case-insensitive).")
      .def("__repr__", [](const DetectorProfile& p) {
        std::ostringstream os;
        os << "DetectorProfile(detail=" << p.detail() << ", gap=" << p.gap_tolerance() << ", len=" << p.min_length()
           << ", prec=" << p.precision() << ")";
        return os.str();
      });
}

// ============================================================================
// PrecisionOptimize binding
// ============================================================================

namespace {

constexpr const char* kSurfaceDoc =
    "Sample the mean magnitude the optimizer maximizes around a line.\n\n"
    "The columns run over the shifts from -search_range_d to search_range_d and\n"
    "the rows over the rotations from -search_range_r to search_range_r, both\n"
    "ends included. A cell of a line without a sample in the image is 0.\n\n"
    "Args:\n"
    "    magnitude: Gradient magnitude image (float32 or int32).\n"
    "    line: Line segment, not changed.\n"
    "    shift_samples: Number of shifts, at least 2.\n"
    "    rotation_samples: Number of rotations, at least 2.\n\n"
    "Returns:\n"
    "    Tuple of (values, value, best_shift, best_rotation, best_value): a float64\n"
    "    array (rotation_samples, shift_samples), the value at the line, and the\n"
    "    shift in pixels, rotation in degrees and value the optimizer finds from\n"
    "    the line within the same ranges.\n\n"
    "Raises:\n"
    "    ValueError: For fewer than 2 samples or another magnitude type.";

/// @brief Compute a surface without the global lock and turn it into a tuple.
py::tuple surface_to_python(const PrecisionOptimize& optimizer,
                            const cv::Mat& magnitude,
                            const LineSegment<double, Vec2>& line,
                            int shift_samples,
                            int rotation_samples) {
  // a copy, which another thread cannot change while the lock is released
  const LineSegment<double, Vec2> base(line, line.octave());
  PrecisionOptimize::Surface surface;
  {
    const py::gil_scoped_release release;
    surface = optimizer.surface(magnitude, base, shift_samples, rotation_samples);
  }
  return py::make_tuple(surface.values, surface.value, surface.best_shift, surface.best_rotation, surface.best_value);
}

}  // namespace

void bind_precision_optimize(py::module_& m) {
  using LST = LineSegment<double, Vec2>;

  m.attr("line_optimizer_has_cppoptlib") = py::bool_(kLineOptimizerHasCppoptlib);

  // PrecisionSearchStrategy enum
  py::enum_<PrecisionSearchStrategy>(m, "PrecisionSearchStrategy",
                                     "Search strategy. BFGS and CG run only when line_optimizer_has_cppoptlib "
                                     "is true; otherwise every value runs L-BFGS-B.")
      .value("BFGS", PrecisionSearchStrategy::BFGS, "BFGS quasi-Newton method.")
      .value("LBFGS", PrecisionSearchStrategy::LBFGS, "Box-constrained L-BFGS-B.")
      .value("CG", PrecisionSearchStrategy::CG, "Conjugate gradient.");

  // PrecisionStopStrategy enum
  py::enum_<PrecisionStopStrategy>(m, "PrecisionStopStrategy", "Stop strategy for precision optimization.")
      .value("DELTA", PrecisionStopStrategy::DELTA, "Stop when objective delta < threshold.")
      .value("GRAD_NORM", PrecisionStopStrategy::GRAD_NORM, "Stop when gradient norm < threshold.");

  // InterpolationMode enum
  py::enum_<InterpolationMode>(m, "InterpolationMode", "Interpolation mode for gradient sampling.")
      .value("NEAREST", InterpolationMode::NEAREST, "Nearest neighbor.")
      .value("NEAREST_ROUND", InterpolationMode::NEAREST_ROUND, "Fast rounded nearest neighbor.")
      .value("BILINEAR", InterpolationMode::BILINEAR, "Bilinear interpolation.")
      .value("BICUBIC", InterpolationMode::BICUBIC, "Bicubic interpolation.");

  // PrecisionOptimize class
  py::class_<PrecisionOptimize>(m, "PrecisionOptimize",
                                "Headless precision optimizer for line segments.\n\n"
                                "Refines line segment positions by maximizing gradient response\n"
                                "along the line within a box of shift and rotation. All parameters are exposed\n"
                                "as a dict-based interface for easy programmatic configuration.\n\n"
                                "Parameters:\n"
                                "    search_range_d: Orthogonal distance search range in pixels (default: 1.0).\n"
                                "    search_range_r: Rotation search range in degrees (default: 1.0).\n"
                                "    interpolation: 0=nearest, 1=nearest_round, 2=bilinear, 3=bicubic (default: 2).\n"
                                "    search_strategy: 0=BFGS, 1=L-BFGS-B, 2=CG (default: 0); BFGS and CG need\n"
                                "        line_optimizer_has_cppoptlib, otherwise every value runs L-BFGS-B.\n"
                                "    stop_strategy: 0=delta, 1=gradient_norm (default: 0).\n"
                                "    stop_delta: Stop criterion threshold (default: 1e-7).\n"
                                "    max_iterations: Maximum iterations, 0=the solver default of 200 (default: 0).\n"
                                "    derivative_precision: Numerical derivative delta (default: 1e-7).\n"
                                "    mean_param: Sample distance in pixels, or number if use_sampled (default: 1.0).\n"
                                "    use_sampled: Take mean_param samples per line (default: false).\n"
                                "    use_fast: Use fast interpolation (default: false).")
      .def(py::init<>(), "Construct with default parameters.")
      .def(py::init([](const py::dict& params) {
             auto opt = std::make_unique<PrecisionOptimize>();
             for (const auto& item : params) {
               auto name = item.first.cast<std::string>();
               py::object val = py::reinterpret_borrow<py::object>(item.second);
               if (py::isinstance<py::bool_>(val)) {
                 opt->value(name, Value(val.cast<bool>()));
               } else if (py::isinstance<py::int_>(val)) {
                 opt->value(name, Value(val.cast<int>()));
               } else {
                 opt->value(name, Value(val.cast<double>()));
               }
             }
             return opt;
           }),
           py::arg("params"),
           "Construct from a dict of parameter names to values.\n\n"
           "Args:\n"
           "    params: Dict mapping parameter names to values.\n\n"
           "Raises:\n"
           "    ValueError: If a name is not a parameter.")
      // Parameter access
      .def(
          "get_params",
          [](const PrecisionOptimize& self) {
            py::dict result;
            for (const auto& nv : self.values()) {
              switch (nv.value.type()) {
                case Value::INT:
                  result[py::str(nv.name)] = nv.value.getInt();
                  break;
                case Value::BOOL:
                  result[py::str(nv.name)] = nv.value.getBool();
                  break;
                case Value::STRING:
                  result[py::str(nv.name)] = nv.value.getString();
                  break;
                default:
                  result[py::str(nv.name)] = nv.value.getDouble();
                  break;
              }
            }
            return result;
          },
          "Get all parameters as a dict.\n\n"
          "Returns:\n"
          "    Dict mapping parameter names to current values.")
      .def(
          "set_params",
          [](PrecisionOptimize& self, const py::dict& params) {
            for (const auto& item : params) {
              auto name = item.first.cast<std::string>();
              py::object val = py::reinterpret_borrow<py::object>(item.second);
              if (py::isinstance<py::bool_>(val)) {
                self.value(name, Value(val.cast<bool>()));
              } else if (py::isinstance<py::int_>(val)) {
                self.value(name, Value(val.cast<int>()));
              } else {
                self.value(name, Value(val.cast<double>()));
              }
            }
          },
          py::arg("params"),
          "Set parameters from a dict.\n\n"
          "Args:\n"
          "    params: Dict mapping parameter names to values.\n\n"
          "Raises:\n"
          "    ValueError: If a name is not a parameter. The names before it are set.")
      .def(
          "param_descriptions",
          [](const PrecisionOptimize& self) {
            py::dict result;
            for (const auto& nv : self.values()) {
              result[py::str(nv.name)] = nv.description;
            }
            return result;
          },
          "Get parameter descriptions as a dict.\n\n"
          "Returns:\n"
          "    Dict mapping parameter names to description strings.")
      // Optimization methods — double precision
      .def(
          "optimize_line",
          [](const PrecisionOptimize& self, const cv::Mat& magnitude, const LST& line) {
            LST copy = line;
            double mean = 0;
            {
              const py::gil_scoped_release release;
              mean = self.optimize_line(magnitude, copy);
            }
            return py::make_tuple(mean, copy);
          },
          py::arg("magnitude"), py::arg("line"),
          "Optimize a single line segment (double precision).\n\n"
          "Refines the line position to maximize gradient response.\n\n"
          "Args:\n"
          "    magnitude: Gradient magnitude image (float32 or int).\n"
          "    line: LineSegment_f64 to optimize.\n\n"
          "Returns:\n"
          "    Tuple of (mean_magnitude, optimized_line) where mean_magnitude is the\n"
          "    maximized mean gradient magnitude along the line; higher is better.")
      // Optimization methods — float precision (converts internally)
      .def(
          "optimize_line",
          [](const PrecisionOptimize& self, const cv::Mat& magnitude, const LineSegment<float, Vec2>& line) {
            LST dbl_line(line);
            double mean = 0;
            {
              const py::gil_scoped_release release;
              mean = self.optimize_line(magnitude, dbl_line);
            }
            return py::make_tuple(mean, LineSegment<float, Vec2>(dbl_line));
          },
          py::arg("magnitude"), py::arg("line"),
          "Optimize a single line segment (float precision).\n\n"
          "Accepts a LineSegment (float) and converts internally to double\n"
          "for the optimizer, then converts back.\n\n"
          "Args:\n"
          "    magnitude: Gradient magnitude image (float32 or int).\n"
          "    line: LineSegment to optimize.\n\n"
          "Returns:\n"
          "    Tuple of (mean_magnitude, optimized_line) where mean_magnitude is the\n"
          "    maximized mean gradient magnitude along the line; higher is better.")
      // optimize_all — double precision
      .def(
          "optimize_all",
          [](const PrecisionOptimize& self, const cv::Mat& magnitude, const std::vector<LST>& lines) {
            std::vector<LST> output;
            std::vector<double> means;
            {
              const py::gil_scoped_release release;
              means = self.optimize_copy(magnitude, lines, output);
            }
            return py::make_tuple(means, output);
          },
          py::arg("magnitude"), py::arg("lines"),
          "Optimize all line segments (double precision).\n\n"
          "Args:\n"
          "    magnitude: Gradient magnitude image (float32 or int).\n"
          "    lines: List of LineSegment_f64 to optimize.\n\n"
          "Returns:\n"
          "    Tuple of (mean_magnitudes, optimized_lines) where mean_magnitudes has\n"
          "    the maximized mean gradient magnitude along each line; higher is better.")
      // optimize_all — float precision (converts internally)
      .def(
          "optimize_all",
          [](const PrecisionOptimize& self, const cv::Mat& magnitude,
             const std::vector<LineSegment<float, Vec2>>& lines) {
            std::vector<LST> dbl_lines;
            dbl_lines.reserve(lines.size());
            for (const auto& seg : lines) {
              dbl_lines.emplace_back(seg);
            }
            std::vector<LST> output;
            std::vector<double> means;
            {
              const py::gil_scoped_release release;
              means = self.optimize_copy(magnitude, dbl_lines, output);
            }
            std::vector<LineSegment<float, Vec2>> result;
            result.reserve(output.size());
            for (const auto& seg : output) {
              result.emplace_back(seg);
            }
            return py::make_tuple(means, result);
          },
          py::arg("magnitude"), py::arg("lines"),
          "Optimize all line segments (float precision).\n\n"
          "Accepts a list of LineSegment (float), converts internally to\n"
          "double for the optimizer, then converts back.\n\n"
          "Args:\n"
          "    magnitude: Gradient magnitude image (float32 or int).\n"
          "    lines: List of LineSegment to optimize.\n\n"
          "Returns:\n"
          "    Tuple of (mean_magnitudes, optimized_lines) where mean_magnitudes has\n"
          "    the maximized mean gradient magnitude along each line; higher is better.")
      // Quality surface
      .def(
          "surface",
          [](const PrecisionOptimize& self, const cv::Mat& magnitude, const LST& line, int shift_samples,
             int rotation_samples) {
            return surface_to_python(self, magnitude, line, shift_samples, rotation_samples);
          },
          py::arg("magnitude"), py::arg("line"), py::arg("shift_samples"), py::arg("rotation_samples"), kSurfaceDoc)
      .def(
          "surface",
          [](const PrecisionOptimize& self, const cv::Mat& magnitude, const LineSegment<float, Vec2>& line,
             int shift_samples, int rotation_samples) {
            return surface_to_python(self, magnitude, LST(line), shift_samples, rotation_samples);
          },
          py::arg("magnitude"), py::arg("line"), py::arg("shift_samples"), py::arg("rotation_samples"), kSurfaceDoc)
      .def("__repr__", [](const PrecisionOptimize&) { return "<PrecisionOptimize>"; });
}

// ============================================================================
// PresetStore binding
// ============================================================================

void bind_preset_store(py::module_& m) {
  py::class_<PresetStore>(m, "PresetStore",
                          "Store of optimized detector parameter presets loaded from JSON.\n\n"
                          "Load presets generated by ``optimize_presets.py`` and retrieve\n"
                          "concrete detector parameters by preset name.\n\n"
                          "Example::\n\n"
                          "    store = le_algorithm.PresetStore('lsd_presets.json')\n"
                          "    params = store.get(le_algorithm.DetectorId.LSD_CC, 'balanced')\n")
      .def(py::init<>(), "Construct an empty preset store.")
      .def(py::init<const std::string&>(), py::arg("json_path"),
           "Load presets from a JSON file.\n\n"
           "Args:\n"
           "    json_path: Path to the presets JSON file.\n\n"
           "Raises:\n"
           "    RuntimeError: If the file cannot be read or parsed.")
      .def_static("from_string", &PresetStore::from_string, py::arg("json_content"),
                  "Parse presets from a JSON string.\n\n"
                  "Args:\n"
                  "    json_content: JSON content as a string.\n\n"
                  "Returns:\n"
                  "    PresetStore populated from the JSON.")
      // Lookup by DetectorId
      .def(
          "get",
          [](const PresetStore& self, DetectorId detector, const std::string& preset) {
            return param_config_to_python(self.get(detector, preset));
          },
          py::arg("detector"), py::arg("preset_name"),
          "Get parameters for a detector and preset.\n\n"
          "Args:\n"
          "    detector: DetectorId enum value.\n"
          "    preset_name: Preset profile name ('fast', 'balanced', 'accurate').\n\n"
          "Returns:\n"
          "    List of {'name': str, 'value': ...} dicts.\n\n"
          "Raises:\n"
          "    IndexError: If detector or preset not found.")
      // Lookup by name string
      .def(
          "get_by_name",
          [](const PresetStore& self, const std::string& detector_name, const std::string& preset) {
            return param_config_to_python(self.get(detector_name, preset));
          },
          py::arg("detector_name"), py::arg("preset_name"),
          "Get parameters by detector name string.\n\n"
          "Args:\n"
          "    detector_name: Detector name (e.g. 'LsdCC').\n"
          "    preset_name: Preset profile name.\n\n"
          "Returns:\n"
          "    List of {'name': str, 'value': ...} dicts.")
      // Score
      .def("score", static_cast<double (PresetStore::*)(DetectorId, const std::string&) const>(&PresetStore::score),
           py::arg("detector"), py::arg("preset_name"),
           "Get the optimization score for a detector preset.\n\n"
           "Returns:\n"
           "    Score value (0-1, higher is better).")
      .def("score_by_name",
           static_cast<double (PresetStore::*)(const std::string&, const std::string&) const>(&PresetStore::score),
           py::arg("detector_name"), py::arg("preset_name"), "Get the optimization score by detector name string.")
      // has()
      .def("has", static_cast<bool (PresetStore::*)(DetectorId, const std::string&) const>(&PresetStore::has),
           py::arg("detector"), py::arg("preset_name"), "Check if a preset exists for the given detector.")
      .def("has_by_name",
           static_cast<bool (PresetStore::*)(const std::string&, const std::string&) const>(&PresetStore::has),
           py::arg("detector_name"), py::arg("preset_name"), "Check if a preset exists by detector name string.")
      .def(
          "carry_over",
          [](const PresetStore& self, const std::vector<py::dict>& params, const std::string& source,
             const std::string& target) {
            return param_config_to_python(self.carry_over(param_config_from_python(params), source, target));
          },
          py::arg("params"), py::arg("source"), py::arg("target"),
          "Carry parameters over from a detector to a variant of it.\n\n"
          "Every number both 'balanced' presets name is multiplied by the ratio\n"
          "of the two, so the balanced parameters of source become those of target.\n\n"
          "Args:\n"
          "    params: List of {'name': str, 'value': ...} dicts for source, as\n"
          "        DetectorProfile.to_params gives them.\n"
          "    source: Name of the detector the parameters are for.\n"
          "    target: Name of the variant.\n\n"
          "Returns:\n"
          "    A new list for target; equal to params if one of the two has no\n"
          "    'balanced' preset.\n\n"
          "Raises:\n"
          "    KeyError: If a dict lacks 'name' or 'value'.\n"
          "    TypeError: If a value is no bool, int, float or str.")
      // Enumeration
      .def("preset_names", &PresetStore::preset_names, "Get all preset profile names in the store.")
      .def("detector_names", &PresetStore::detector_names, "Get all detector names that have presets.")
      .def("empty", &PresetStore::empty, "Check if the store is empty.")
      .def("num_detectors", &PresetStore::num_detectors, "Get the number of detectors with presets.")
      // Constants
      .def_property_readonly_static(
          "FAST", [](const py::object&) { return PresetStore::FAST; },
          "Default preset name: 'fast' (optimized for Precision).")
      .def_property_readonly_static(
          "BALANCED", [](const py::object&) { return PresetStore::BALANCED; },
          "Default preset name: 'balanced' (optimized for F1).")
      .def_property_readonly_static(
          "ACCURATE", [](const py::object&) { return PresetStore::ACCURATE; },
          "Default preset name: 'accurate' (optimized for Recall).")
      .def("__repr__", [](const PresetStore& s) {
        std::ostringstream os;
        os << "<PresetStore: " << s.num_detectors() << " detectors";
        if (!s.empty()) {
          os << ", presets=[";
          auto names = s.preset_names();
          for (size_t i = 0; i < names.size(); ++i) {
            if (i > 0) os << ", ";
            os << names[i];
          }
          os << "]";
        }
        os << ">";
        return os.str();
      });
}

// ============================================================================
// Line significance binding
// ============================================================================

void bind_line_nfa(py::module_& m) {
  using LST = LineSegment<double, Vec2>;

  m.def(
      "line_nfa_contrast",
      [](const std::vector<LST>& lines, const cv::Mat& magnitude) { return line_nfa_contrast(lines, magnitude); },
      py::arg("lines"), py::arg("magnitude"), py::call_guard<py::gil_scoped_release>(),
      "Significance of each line by the smallest gradient magnitude along it.\n\n"
      "Args:\n"
      "    lines: List of LineSegment_f64.\n"
      "    magnitude: Gradient magnitude, one channel of uint8, int16, int32,\n"
      "        float32 or float64.\n\n"
      "Returns:\n"
      "    -log10(NFA) per line, higher is more significant; -1 for a line of\n"
      "    fewer than two pixels. The values depend on all the lines given.\n\n"
      "Raises:\n"
      "    ValueError: If the image or a line is not usable.");

  m.def(
      "line_nfa_orientation",
      [](const std::vector<LST>& lines, const cv::Mat& gx, const cv::Mat& gy, double tau, double p) {
        return line_nfa_orientation(lines, gx, gy, tau, p);
      },
      py::arg("lines"), py::arg("gx"), py::arg("gy"), py::arg("tau") = 22.5, py::arg("p") = 0.125,
      py::call_guard<py::gil_scoped_release>(),
      "Significance of each line by how many gradients agree with its normal.\n\n"
      "Args:\n"
      "    lines: List of LineSegment_f64.\n"
      "    gx: Gradient in x, one channel of uint8, int16, int32, float32 or\n"
      "        float64.\n"
      "    gy: Gradient in y, of the size of gx.\n"
      "    tau: Angle tolerance in degrees.\n"
      "    p: Probability that a pixel is aligned by chance.\n\n"
      "Returns:\n"
      "    -log10(NFA) per line, higher is more significant; -1 for a line of\n"
      "    fewer than two pixels.\n\n"
      "Raises:\n"
      "    ValueError: If an image, a parameter or a line is not usable.");
}

// ============================================================================
// LineContinuityOptimizer binding
// ============================================================================

template <class FT>
void bind_line_continuity_optimizer(py::module_& m, const std::string& suffix) {
  using LCO = LineContinuityOptimizer<FT>;
  using LST = LineSegment<FT, Vec2>;
  const std::string cls = "LineContinuityOptimizer" + suffix;

  // ContinuityMergeType enum (only bind once for the primary suffix)
  if (suffix.empty()) {
    py::enum_<ContinuityMergeType>(m, "ContinuityMergeType", "Merge strategy for LineContinuityOptimizer.")
        .value("STANDARD", ContinuityMergeType::STANDARD, "Use furthest endpoints of the pair.")
        .value("AVG", ContinuityMergeType::AVG, "Average endpoint positions.");
  }

  py::class_<LCO>(m, cls.c_str(),
                  ("Unified line segment continuity optimizer" + suffix +
                   ".\n\n"
                   "Provides two modes that share the same geometric constraints:\n\n"
                   "**Mode 1 — geometry-only merge** (``optimize`` without magnitude):\n"
                   "Merges collinear segment pairs passing angle, endpoint distance,\n"
                   "perpendicular distance, and parallel gap checks.\n\n"
                   "**Mode 2 — gradient-assisted merge** (``optimize`` with magnitude):\n"
                   "Same geometric loop but pairs can also be merged when gradient\n"
                   "evidence along the connecting path meets the threshold.")
                      .c_str())
      .def(py::init<>(), "Construct with default parameters.")
      .def(py::init<FT, FT, FT, FT, ContinuityMergeType>(), py::arg("max_dist") = FT(20),
           py::arg("angle_error") = FT(5), py::arg("distance_error") = FT(3), py::arg("parallel_error") = FT(10),
           py::arg("merge_type") = ContinuityMergeType::STANDARD, "Construct with geometry-only parameters.")
      .def(py::init<FT, FT, FT, FT, ContinuityMergeType, FT, FT>(), py::arg("max_dist"), py::arg("angle_error"),
           py::arg("distance_error"), py::arg("parallel_error"), py::arg("merge_type"), py::arg("accuracy"),
           py::arg("threshold"), "Construct with full parameters (merge + gradient).")
      .def(py::init([](const py::dict& params) {
             auto opt = std::make_unique<LCO>();
             for (const auto& item : params) {
               auto name = item.first.cast<std::string>();
               py::object val = py::reinterpret_borrow<py::object>(item.second);
               if (py::isinstance<py::bool_>(val)) {
                 opt->value(name, Value(val.cast<bool>()));
               } else if (py::isinstance<py::int_>(val)) {
                 opt->value(name, Value(val.cast<int>()));
               } else {
                 opt->value(name, Value(val.cast<double>()));
               }
             }
             return opt;
           }),
           py::arg("params"), "Construct from a dict of parameter names to values.")
      // Parameter access (dict-based, matching PrecisionOptimize style)
      .def(
          "get_params",
          [](const LCO& self) {
            py::dict result;
            for (const auto& nv : self.values()) {
              switch (nv.value.type()) {
                case Value::INT:
                  result[py::str(nv.name)] = nv.value.getInt();
                  break;
                case Value::BOOL:
                  result[py::str(nv.name)] = nv.value.getBool();
                  break;
                default:
                  result[py::str(nv.name)] = nv.value.getDouble();
                  break;
              }
            }
            return result;
          },
          "Get all parameters as a dict.")
      .def(
          "set_params",
          [](LCO& self, const py::dict& params) {
            for (const auto& item : params) {
              auto name = item.first.cast<std::string>();
              py::object val = py::reinterpret_borrow<py::object>(item.second);
              if (py::isinstance<py::bool_>(val)) {
                self.value(name, Value(val.cast<bool>()));
              } else if (py::isinstance<py::int_>(val)) {
                self.value(name, Value(val.cast<int>()));
              } else {
                self.value(name, Value(val.cast<double>()));
              }
            }
          },
          py::arg("params"), "Set parameters from a dict.")
      .def(
          "param_descriptions",
          [](const LCO& self) {
            py::dict result;
            for (const auto& nv : self.values()) {
              result[py::str(nv.name)] = nv.description;
            }
            return result;
          },
          "Get parameter descriptions as a dict.")
      // Variant 1: geometry-only merge
      .def(
          "optimize",
          [](const LCO& self, const std::vector<LST>& input) {
            std::vector<LST> output;
            self.optimize(input, output);
            return output;
          },
          py::arg("input"),
          "Merge line segments using geometry constraints only.\n\n"
          "Args:\n"
          "    input: Input line segments.\n\n"
          "Returns:\n"
          "    List of merged line segments.")
      // Variant 2: gradient-assisted merge
      .def(
          "optimize",
          [](const LCO& self, const std::vector<LST>& input, const cv::Mat& magnitude) {
            std::vector<LST> output;
            self.optimize(input, output, magnitude);
            return output;
          },
          py::arg("input"), py::arg("magnitude"),
          "Merge line segments with gradient-assisted bridging.\n\n"
          "Args:\n"
          "    input: Input line segments.\n"
          "    magnitude: Gradient magnitude image (float32/float64).\n\n"
          "Returns:\n"
          "    List of merged line segments.")
      // Variant 3: gradient-assisted with auto magnitude
      .def(
          "optimize_with_image",
          [](const LCO& self, const std::vector<LST>& input, const cv::Mat& src) {
            std::vector<LST> output;
            cv::Mat magnitude;
            self.optimize(input, output, src, magnitude);
            return py::make_tuple(output, magnitude);
          },
          py::arg("input"), py::arg("src"),
          "Merge with gradient-assisted bridging, computing magnitude from image.\n\n"
          "Args:\n"
          "    input: Input line segments.\n"
          "    src: Source grayscale image.\n\n"
          "Returns:\n"
          "    Tuple of (merged_lines, magnitude_image).")
      .def("__repr__", [cls](const LCO&) { return "<" + cls + ">"; });
}

// ============================================================================
// Combined binding
// ============================================================================

template <class FT>
void bind_algorithm(py::module_& m, const std::string& suffix) {
  bind_line_merge<FT>(m, suffix);
  bind_line_connect<FT>(m, suffix);
  bind_accuracy_measure<FT>(m, suffix);
  bind_line_continuity_optimizer<FT>(m, suffix);
}

// Explicit template instantiations
template void bind_line_merge<float>(py::module_&, const std::string&);
template void bind_line_merge<double>(py::module_&, const std::string&);
template void bind_line_connect<float>(py::module_&, const std::string&);
template void bind_line_connect<double>(py::module_&, const std::string&);
template void bind_accuracy_measure<float>(py::module_&, const std::string&);
template void bind_accuracy_measure<double>(py::module_&, const std::string&);
template void bind_line_continuity_optimizer<float>(py::module_&, const std::string&);
template void bind_line_continuity_optimizer<double>(py::module_&, const std::string&);
template void bind_algorithm<float>(py::module_&, const std::string&);
template void bind_algorithm<double>(py::module_&, const std::string&);

}  // namespace python
}  // namespace lsfm
