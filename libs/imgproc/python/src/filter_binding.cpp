/// @file filter_binding.cpp
/// @brief Templated pybind11 bindings for the imgproc filter hierarchy.
///
/// Implements the templated binding functions declared in filter_binding.hpp
/// and provides explicit template instantiations for the standard presets:
///
///   | Suffix  | IT     | GT     | MT     | DT     | LT     |
///   |---------|--------|--------|--------|--------|--------|
///   | (none)  | uchar  | short  | float  | float  | int    |
///   | _16u    | ushort | float  | float  | float  | int    |
///   | _f32    | float  | float  | float  | float  | float  |
///   | _f64    | double | double | double | double | double |

#include "filter_binding.hpp"

#include <cvnp/cvnp.h>
#include <imgproc/derivative_gradient.hpp>
#include <imgproc/direction_display.hpp>
#include <imgproc/filter.hpp>
#include <imgproc/gradient.hpp>
#include <imgproc/gradient_arrows.hpp>
#include <imgproc/laplace.hpp>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <utility/range.hpp>
#include <utility/value.hpp>
#include <utility/value_manager.hpp>

#include <cmath>
#include <limits>
#include <string>
#include <tuple>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// Templated trampoline classes for abstract interfaces
// ============================================================================

/// @brief Trampoline enabling Python subclassing of FilterI<IT>.
///
/// Every override looks up the name the method has in Python, not its C++ name.
/// @tparam IT Input image pixel type
template <class IT>
class PyFilterI : public FilterI<IT> {
 public:
  PyFilterI() = default;

  Range<IT> intensityRange() const override {
    PYBIND11_OVERRIDE_PURE_NAME(Range<IT>, FilterI<IT>, "intensity_range", intensityRange);
  }

  void process(const cv::Mat& img) override { PYBIND11_OVERRIDE_PURE(void, FilterI<IT>, process, img); }

  FilterResults results() const override { PYBIND11_OVERRIDE_PURE(FilterResults, FilterI<IT>, results); }

  std::string name() const override { PYBIND11_OVERRIDE_PURE(std::string, FilterI<IT>, name); }
};

/// @brief Trampoline enabling Python subclassing of GradientI<IT,GT,MT,DT>.
template <class IT, class GT, class MT, class DT>
class PyGradientI : public GradientI<IT, GT, MT, DT> {
  using Base = GradientI<IT, GT, MT, DT>;
  using GradientRange = typename Base::GradientRange;

 public:
  PyGradientI() = default;

  Range<IT> intensityRange() const override {
    PYBIND11_OVERRIDE_PURE_NAME(Range<IT>, Base, "intensity_range", intensityRange);
  }

  void process(const cv::Mat& img) override { PYBIND11_OVERRIDE_PURE(void, Base, process, img); }

  FilterResults results() const override { PYBIND11_OVERRIDE_PURE(FilterResults, Base, results); }

  std::string name() const override { PYBIND11_OVERRIDE_PURE(std::string, Base, name); }

  cv::Mat magnitude() const override { PYBIND11_OVERRIDE_PURE(cv::Mat, Base, magnitude); }

  Range<MT> magnitudeRange() const override {
    PYBIND11_OVERRIDE_PURE_NAME(Range<MT>, Base, "magnitude_range", magnitudeRange);
  }

  MT magnitudeThreshold(double val) const override {
    PYBIND11_OVERRIDE_NAME(MT, Base, "magnitude_threshold", magnitudeThreshold, val);
  }

  cv::Mat direction() const override { PYBIND11_OVERRIDE_PURE(cv::Mat, Base, direction); }

  Range<DT> directionRange() const override {
    PYBIND11_OVERRIDE_PURE_NAME(Range<DT>, Base, "direction_range", directionRange);
  }

  cv::Mat gx() const override { PYBIND11_OVERRIDE(cv::Mat, Base, gx); }

  cv::Mat gy() const override { PYBIND11_OVERRIDE(cv::Mat, Base, gy); }

  GradientRange gradientRange() const override {
    PYBIND11_OVERRIDE_NAME(GradientRange, Base, "gradient_range", gradientRange);
  }
};

/// @brief Trampoline enabling Python subclassing of LaplaceI<IT,LT>.
template <class IT, class LT>
class PyLaplaceI : public LaplaceI<IT, LT> {
  using Base = LaplaceI<IT, LT>;

 public:
  PyLaplaceI() = default;

  Range<IT> intensityRange() const override {
    PYBIND11_OVERRIDE_PURE_NAME(Range<IT>, Base, "intensity_range", intensityRange);
  }

  void process(const cv::Mat& img) override { PYBIND11_OVERRIDE_PURE(void, Base, process, img); }

  FilterResults results() const override { PYBIND11_OVERRIDE_PURE(FilterResults, Base, results); }

  std::string name() const override { PYBIND11_OVERRIDE_PURE(std::string, Base, name); }

  cv::Mat laplace() const override { PYBIND11_OVERRIDE_PURE(cv::Mat, Base, laplace); }

  Range<LT> laplaceRange() const override {
    PYBIND11_OVERRIDE_PURE_NAME(Range<LT>, Base, "laplace_range", laplaceRange);
  }

  LT laplaceThreshold(double val) const override {
    PYBIND11_OVERRIDE_NAME(LT, Base, "laplace_threshold", laplaceThreshold, val);
  }
};

// ============================================================================
// Core type bindings (non-templated, called once)
// ============================================================================

/// @brief Helper to bind a single Range<T> specialization.
/// @tparam T The scalar type for the range
/// @param m Module
/// @param name Python class name (e.g. "RangeD")
/// @param doc Brief docstring
template <class T>
static void bind_range(py::module_& m, const char* name, const char* doc) {
  py::class_<Range<T>>(m, name, doc)
      .def(py::init<T, T>(), py::arg("lower") = T{0}, py::arg("upper") = T{0})
      .def_readwrite("lower", &Range<T>::lower, "Lower bound.")
      .def_readwrite("upper", &Range<T>::upper, "Upper bound.")
      .def("size", &Range<T>::size, "Absolute size of range.")
      .def("swap", &Range<T>::swap, "Swap lower and upper bounds.")
      .def("__repr__", [name](const Range<T>& r) {
        // Promote small integer types to int to avoid -Wsign-promo with std::to_string.
        if constexpr (sizeof(T) < sizeof(int)) {
          return std::string(name) + "(lower=" + std::to_string(static_cast<int>(r.lower)) +
                 ", upper=" + std::to_string(static_cast<int>(r.upper)) + ")";
        } else {
          return std::string(name) + "(lower=" + std::to_string(r.lower) + ", upper=" + std::to_string(r.upper) + ")";
        }
      });
}

/// @brief Python's name for the type a Value holds, "none" if it is unset.
static std::string value_type_name(const Value& v) {
  switch (v.type()) {
    case Value::FLOAT:
      return "float";
    case Value::INT:
      return "int";
    case Value::BOOL:
      return "bool";
    case Value::STRING:
      return "str";
    case Value::NOT_A_VALUE:
      break;
  }
  return "none";
}

/// @brief The content of a Value as a plain Python object, None if it is unset.
static py::object value_to_python(const Value& v) {
  switch (v.type()) {
    case Value::FLOAT:
      return py::float_(v.getDouble());
    case Value::INT:
      return py::int_(v.getInt64());
    case Value::BOOL:
      return py::bool_(v.getBool());
    case Value::STRING:
      return py::str(v.getString());
    case Value::NOT_A_VALUE:
      break;
  }
  return py::none();
}

/// @brief Get the value of a parameter by name.
/// @param vm Manager that holds the parameter
/// @param name Name of the parameter
/// @return The current value
/// @throws py::key_error for a name that is not registered
static Value registered_value(const ValueManager& vm, const std::string& name) {
  const ValueManager::NameValuePair pair = vm.valuePair(name);
  if (pair.name.empty()) throw py::key_error("unknown parameter '" + name + "'");
  return pair.value;
}

void bind_core_types(py::module_& m) {
  // Range specializations for every type used across all presets.
  bind_range<double>(m, "RangeD", "Value range with double bounds.");
  bind_range<float>(m, "RangeF", "Value range with float bounds.");
  bind_range<int>(m, "RangeI", "Value range with int32 bounds.");
  bind_range<short>(m, "RangeS", "Value range with int16 bounds.");
  bind_range<uchar>(m, "RangeUChar", "Value range with uint8 bounds (0-255).");
  bind_range<ushort>(m, "RangeUShort", "Value range with uint16 bounds (0-65535).");

  // --- FilterData ---
  py::class_<FilterData>(m, "FilterData",
                         "Container for filter output data with associated value range.\n"
                         "Stores a numpy array along with the expected range of values.")
      .def(py::init<>())
      .def(py::init<const cv::Mat&, double, double>(), py::arg("data"), py::arg("lower") = 0.0, py::arg("upper") = 0.0)
      .def_readwrite("data", &FilterData::data, "The filter output as numpy array.")
      .def_readwrite("range", &FilterData::range, "The expected value range for data.")
      .def("__repr__", [](const FilterData& fd) {
        std::string shape =
            fd.data.empty() ? "empty" : std::to_string(fd.data.rows) + "x" + std::to_string(fd.data.cols);
        return "FilterData(shape=" + shape + ", range=[" + std::to_string(fd.range.lower) + ", " +
               std::to_string(fd.range.upper) + "])";
      });

  // --- Value ---
  // The bool and int constructors take no conversions: with them a large integer or a NumPy float becomes a bool.
  // bool comes before int, because a Python bool is an int too.
  py::class_<Value>(m, "Value", "Type-safe variant supporting float, int, bool, and string.")
      .def(py::init<bool>(), py::arg("val").noconvert())
      .def(py::init<int64_t>(), py::arg("val").noconvert())
      .def(py::init<double>(), py::arg("val") = 0.0)
      .def(py::init<const std::string&>(), py::arg("val"))
      .def("get_int", &Value::getInt64, "Get value as integer.")
      .def("get_float", &Value::getFloat, "Get value as float.")
      .def("get_double", &Value::getDouble, "Get value as double.")
      .def("get_bool", &Value::getBool, "Get value as bool.")
      .def("get_string", &Value::getString, "Get value as string.")
      .def("to_string", &Value::toString, "Convert to string representation.")
      .def_property_readonly("type_name", &value_type_name,
                             "Type of the value: 'float', 'int', 'bool', 'str', or 'none' if it is unset.")
      .def_property_readonly("value", &value_to_python,
                             "The value as a plain Python float, int, bool or str, or None if it is unset.")
      .def("__repr__", [](const Value& v) { return "Value(" + v.toString() + ")"; });

  // --- ValueManager ---
  py::class_<ValueManager>(m, "ValueManager",
                           "Base class for runtime-configurable parameters.\n"
                           "Provides get/set access to named algorithm parameters.")
      .def(
          "values",
          [](const ValueManager& vm) {
            auto nvv = vm.values();
            py::dict d;
            for (const auto& nv : nvv) {
              d[py::cast(nv.name)] = py::cast(nv.value);
            }
            return d;
          },
          "Get all parameters as a dict {name: Value}.")
      .def(
          "descriptions",
          [](const ValueManager& vm) {
            py::dict d;
            for (const auto& nv : vm.values()) {
              d[py::cast(nv.name)] = py::cast(nv.description);
            }
            return d;
          },
          "Get the description of every parameter as a dict {name: str}.")
      .def(
          "get_value", [](const ValueManager& vm, const std::string& n) { return registered_value(vm, n); },
          py::arg("name"), "Get parameter value by name. Raises KeyError for a name that is not registered.")
      .def(
          "set_value", [](ValueManager& vm, const std::string& n, const Value& v) { vm.value(n, v); }, py::arg("name"),
          py::arg("value"), "Set parameter value by name.")
      .def(
          "set_int", [](ValueManager& vm, const std::string& n, int v) { vm.value(n, Value(v)); }, py::arg("name"),
          py::arg("value"), "Set integer parameter by name.")
      .def(
          "set_float", [](ValueManager& vm, const std::string& n, double v) { vm.value(n, Value(v)); }, py::arg("name"),
          py::arg("value"), "Set float parameter by name.")
      .def(
          "set_double", [](ValueManager& vm, const std::string& n, double v) { vm.value(n, Value(v)); },
          py::arg("name"), py::arg("value"), "Set floating-point parameter by name (same as set_float).")
      .def(
          "set_bool", [](ValueManager& vm, const std::string& n, bool v) { vm.value(n, Value(v)); }, py::arg("name"),
          py::arg("value"), "Set boolean parameter by name.")
      .def(
          "set_string", [](ValueManager& vm, const std::string& n, const std::string& v) { vm.value(n, Value(v)); },
          py::arg("name"), py::arg("value"), "Set string parameter by name.")
      .def(
          "get_int", [](const ValueManager& vm, const std::string& n) { return registered_value(vm, n).getInt64(); },
          py::arg("name"), "Get parameter by name as integer.")
      .def(
          "get_float", [](const ValueManager& vm, const std::string& n) { return registered_value(vm, n).getDouble(); },
          py::arg("name"), "Get parameter by name as float.")
      .def(
          "get_double",
          [](const ValueManager& vm, const std::string& n) { return registered_value(vm, n).getDouble(); },
          py::arg("name"), "Get parameter by name as float (same as get_float).")
      .def(
          "get_bool", [](const ValueManager& vm, const std::string& n) { return registered_value(vm, n).getBool(); },
          py::arg("name"), "Get parameter by name as bool.")
      .def(
          "get_string",
          [](const ValueManager& vm, const std::string& n) { return registered_value(vm, n).getString(); },
          py::arg("name"), "Get parameter by name as string.");
}

// ============================================================================
// Display mapping
// ============================================================================

/// @brief Map a single-channel array linearly to 8 bit.
/// @param img Array with at least one element
/// @return The 8-bit array and the lowest and highest finite value of img
static std::tuple<cv::Mat, double, double> map_to_8bit(const cv::Mat& img) {
  const bool floating = img.depth() == CV_32F || img.depth() == CV_64F;
  // the bound has to fit the depth: a comparison converts it to that depth
  const double bound = img.depth() == CV_32F ? static_cast<double>(std::numeric_limits<float>::max())
                                             : std::numeric_limits<double>::max();
  cv::Mat finite;  // stays empty for integers, which selects every element
  if (floating) {
    finite = cv::abs(img) <= bound;  // false for NaN and infinity
  }

  double lowest = 0.0;
  double highest = 0.0;
  cv::minMaxLoc(img, &lowest, &highest, nullptr, nullptr, finite);

  // A few rows at a time through one small buffer: copies of the whole array in
  // double would cost more than the mapping itself.
  constexpr int stripe = 16;
  // the range of two finite doubles can exceed a double, so both ends are halved
  const double half = std::isfinite(highest - lowest) ? 1.0 : 0.5;
  // fma, since fast-math would turn the difference of the halves into half of the difference
  const double factor = highest > lowest ? 255.0 / std::fma(highest, half, -(lowest * half)) : 0.0;
  cv::Mat out(img.size(), CV_8U);
  cv::Mat shifted;
  for (int row = 0; row < img.rows; row += stripe) {
    const cv::Range rows(row, std::min(row + stripe, img.rows));
    // subtracted first and in double, so a small range on a large offset survives
    if (half < 1.0) {
      img.rowRange(rows).convertTo(shifted, CV_64F, half);
      cv::subtract(shifted, cv::Scalar(lowest * half), shifted);
    } else {
      cv::subtract(img.rowRange(rows), cv::Scalar(lowest), shifted, cv::noArray(), CV_64F);
    }
    // scaled in double too: the scaling to 8 bit works in single precision
    shifted.convertTo(shifted, CV_64F, factor);
    shifted.convertTo(out.rowRange(rows), CV_8U);
  }

  if (floating) {
    // converting a non-finite value to an integer differs between processors
    out.setTo(0, ~finite);
    out.setTo(255, img > bound);
  }
  return {out, lowest, highest};
}

void bind_display(py::module_& m) {
  m.def(
      "to_display",
      [](const cv::Mat& array) {
        if (array.empty() || array.channels() != 1) {
          throw py::value_error("to_display: expected a non-empty array of one channel");
        }
        std::tuple<cv::Mat, double, double> mapped;
        {
          const py::gil_scoped_release release;
          mapped = map_to_8bit(array);
        }
        const auto& [image, lowest, highest] = mapped;
        return py::make_tuple(image, lowest, highest);
      },
      py::arg("array"),
      "Map an array to 8 bit for display.\n\n"
      "The lowest value of the array becomes 0 and the highest 255, linearly in\n"
      "between. A constant array becomes all 0. NaN and infinity do not count for\n"
      "the range: NaN and -inf become 0, +inf becomes 255. Without any finite value\n"
      "the range is (0, 0). The array has one channel of uint8, int8, uint16, int16,\n"
      "int32, float32 or float64.\n\n"
      "Returns (image, lowest, highest), a new uint8 array of the same size and the\n"
      "two values that 0 and 255 stand for. Another shape or type raises a\n"
      "ValueError.");
}

void bind_direction_to_display(py::module_& m) {
  m.def(
      "direction_to_display",
      [](const cv::Mat& gx, const cv::Mat& gy) {
        std::tuple<cv::Mat, double, double> mapped;
        {
          const py::gil_scoped_release release;
          mapped = direction_to_display(gx, gy);
        }
        const auto& [image, lowest, highest] = mapped;
        return py::make_tuple(image, lowest, highest);
      },
      py::arg("gx"), py::arg("gy"),
      "Map the gradient direction atan2(gy, gx) to 8 bit for display.\n\n"
      "The same pixels and range as to_display of the float64 direction in\n"
      "radians, in a fraction of the time and without computing that array.\n\n"
      "gx and gy are int16 arrays of one size with one channel. Returns (image,\n"
      "lowest, highest) as to_display does. Another type or size, or an empty\n"
      "array, raises a ValueError.");
}

void bind_gradient_arrows(py::module_& m) {
  m.def("gradient_arrows", &gradient_arrows, py::arg("gx"), py::arg("gy"), py::arg("magnitude"), py::arg("cell"),
        py::arg("threshold"), py::arg("scaled"), py::call_guard<py::gil_scoped_release>(),
        "One arrow per square block of pixels, along the block's mean gradient.\n\n"
        "gx, gy and magnitude are arrays of one size with one channel of int16,\n"
        "int32, float32 or float64. A block of cell x cell pixels, cut by the right\n"
        "and lower border, is kept if its mean magnitude is above the threshold and\n"
        "its mean gradient is not zero. Its arrow runs from center - v to center + v,\n"
        "where v is the mean gradient over the largest mean-gradient length of all\n"
        "blocks, or over its own length without scaling, times cell / 2.\n\n"
        "Returns a float32 array (n, 4) of x1, y1, x2, y2 in pixel coordinates, a\n"
        "pixel (x, y) being centered at (x, y). Another type or size, or a cell\n"
        "below 1, raises a ValueError.");
  m.def("angle_arrows", &angle_arrows, py::arg("angle"), py::arg("weight"), py::arg("cell"), py::arg("threshold"),
        py::arg("scaled"), py::call_guard<py::gil_scoped_release>(),
        "One arrow per square block of pixels, along the block's mean angle.\n\n"
        "angle (radians, float32 or float64) and weight (at least 0) are arrays of\n"
        "one size with one channel. A block's angle is that of the sum of its unit\n"
        "vectors, each weighted by its weight. The blocks, the arrows' places and\n"
        "lengths are those of gradient_arrows, with the mean weight in place of the\n"
        "magnitude and of the gradient's length. 0 points right, pi / 2 down.\n\n"
        "Returns a float32 array (n, 4) of x1, y1, x2, y2 in pixel coordinates.\n"
        "Another type or size, or a cell below 1, raises a ValueError.");
}

// ============================================================================
// Templated interface bindings
// ============================================================================

template <class IT>
void bind_filter_interface(py::module_& m, const std::string& suffix) {
  using FI = FilterI<IT>;
  const std::string cls = "FilterI" + suffix;

  py::class_<FI, ValueManager, PyFilterI<IT>>(m, cls.c_str(),
                                              ("Abstract base interface for image filters" + suffix +
                                               ".\n\n"
                                               "Subclass from Python or use concrete implementations.")
                                                  .c_str())
      .def(py::init<>())
      .def("intensity_range", &FI::intensityRange, "Get the expected input image intensity range.")
      .def("process", &FI::process, py::arg("img"), "Process the input image through the filter.")
      .def("results", &FI::results, "Get all filter outputs as a dict of {name: FilterData}.")
      .def("name", &FI::name, "Get the name identifier of this filter.");
}

template <class IT, class GT, class MT, class DT>
void bind_gradient_interface(py::module_& m, const std::string& suffix) {
  using GI = GradientI<IT, GT, MT, DT>;
  using FI = FilterI<IT>;
  const std::string cls = "GradientI" + suffix;

  py::class_<GI, FI, PyGradientI<IT, GT, MT, DT>>(m, cls.c_str(),
                                                  ("Abstract gradient computation interface" + suffix +
                                                   ".\n\n"
                                                   "Provides magnitude, direction, and derivative access.")
                                                      .c_str())
      .def(py::init<>())
      .def("magnitude", &GI::magnitude, "Get the gradient magnitude image as numpy array.")
      .def("magnitude_range", &GI::magnitudeRange, "Get the expected magnitude value range.")
      .def("magnitude_threshold", &GI::magnitudeThreshold, py::arg("val"),
           "Convert normalized threshold [0,1] to magnitude threshold.")
      .def("direction", &GI::direction, "Get the gradient direction image as numpy array.")
      .def("direction_range", &GI::directionRange, "Get the direction value range.")
      .def("gx", &GI::gx, "Get X-direction gradient as numpy array.")
      .def("gy", &GI::gy, "Get Y-direction gradient as numpy array.")
      .def("gradient_range", &GI::gradientRange, "Get the gradient value range for single direction.");
}

template <class IT, class LT>
void bind_laplace_interface(py::module_& m, const std::string& suffix) {
  using LI = LaplaceI<IT, LT>;
  using FI = FilterI<IT>;
  const std::string cls = "LaplaceI" + suffix;

  py::class_<LI, FI, PyLaplaceI<IT, LT>>(m, cls.c_str(), ("Abstract Laplacian filter interface" + suffix + ".").c_str())
      .def(py::init<>())
      .def("laplace", &LI::laplace, "Get the Laplacian response image as numpy array.")
      .def("laplace_range", &LI::laplaceRange, "Get the expected Laplacian value range.")
      .def("laplace_threshold", &LI::laplaceThreshold, py::arg("val"),
           "Convert normalized threshold [0,1] to Laplacian threshold.");
}

// ============================================================================
// Templated concrete filter bindings
// ============================================================================

template <class IT, class GT, class MT, class DT>
void bind_derivative_gradient(py::module_& m, const std::string& suffix) {
  using GI = GradientI<IT, GT, MT, DT>;
  using GradBase = Gradient<IT, GT, MT, DT>;
  using SobelGrad = DerivativeGradient<IT, GT, MT, DT, SobelDerivative, Magnitude, Direction>;
  using ColorSobelGrad = DerivativeGradient<IT, GT, MT, DT, ColorSobelDerivative, Magnitude, Direction>;
  using ScharrGrad = DerivativeGradient<IT, GT, MT, DT, ScharrDerivative, Magnitude, Direction>;
  using PrewittGrad = DerivativeGradient<IT, GT, MT, DT, PrewittDerivative, Magnitude, Direction>;

  const IT lo = std::numeric_limits<IT>::lowest();
  const IT hi = std::numeric_limits<IT>::max();

  // Intermediate base: Gradient<IT, GT, MT, DT>
  // The py::class_ registers the type with the module; nothing else names it.
  py::class_<GradBase, GI>(m, ("GradientBase" + suffix).c_str(),  // NOLINT(bugprone-unused-raii)
                           "Base gradient implementation (not directly constructible).");

  // --- SobelGradient ---
  py::class_<SobelGrad, GradBase>(m, ("SobelGradient" + suffix).c_str(),
                                  ("Gradient computation using Sobel derivative operator" + suffix +
                                   ".\n\n"
                                   "Computes image gradients using 3x3 or larger Sobel kernels.\n"
                                   "Parameters (via set_value/set_int):\n"
                                   "    'grad_kernel_size': Kernel size, odd, 3 to 31. Default: 3.")
                                      .c_str())
      .def(py::init<IT, IT>(), py::arg("int_lower") = lo, py::arg("int_upper") = hi,
           "Construct with intensity range bounds.")
      .def("process", static_cast<void (SobelGrad::*)(const cv::Mat&)>(&SobelGrad::process), py::arg("img"),
           "Process input image to compute Sobel gradients.", py::call_guard<py::gil_scoped_release>())
      .def("magnitude", &SobelGrad::magnitude)
      .def("direction", &SobelGrad::direction)
      .def("gx", &SobelGrad::gx)
      .def("gy", &SobelGrad::gy)
      .def("magnitude_range", &SobelGrad::magnitudeRange)
      .def("direction_range", &SobelGrad::directionRange)
      .def("gradient_range", &SobelGrad::gradientRange)
      .def("name", &SobelGrad::name)
      .def("results", &SobelGrad::results)
      .def("intensity_range", &SobelGrad::intensityRange);

  // --- ColorSobelGradient ---
  py::class_<ColorSobelGrad, GradBase>(m, ("ColorSobelGradient" + suffix).c_str(),
                                       ("Sobel gradient of a color image, over all channels at once" + suffix +
                                        ".\n\n"
                                        "Finds edges between colors of the same brightness. The direction is that in\n"
                                        "which the color changes most, the length the root mean square of the\n"
                                        "channels' changes along it. On one channel it is the Sobel gradient.\n"
                                        "Parameters (via set_value/set_int):\n"
                                        "    'grad_kernel_size': Kernel size (3 to 31, odd). Default: 3.")
                                           .c_str())
      .def(py::init<IT, IT>(), py::arg("int_lower") = lo, py::arg("int_upper") = hi,
           "Construct with intensity range bounds.")
      .def("process", static_cast<void (ColorSobelGrad::*)(const cv::Mat&)>(&ColorSobelGrad::process), py::arg("img"),
           "Process an image with any number of channels.", py::call_guard<py::gil_scoped_release>())
      .def("magnitude", &ColorSobelGrad::magnitude)
      .def("direction", &ColorSobelGrad::direction)
      .def("gx", &ColorSobelGrad::gx)
      .def("gy", &ColorSobelGrad::gy)
      .def("magnitude_range", &ColorSobelGrad::magnitudeRange)
      .def("direction_range", &ColorSobelGrad::directionRange)
      .def("gradient_range", &ColorSobelGrad::gradientRange)
      .def("name", &ColorSobelGrad::name)
      .def("results", &ColorSobelGrad::results)
      .def("intensity_range", &ColorSobelGrad::intensityRange);

  // --- ScharrGradient ---
  py::class_<ScharrGrad, GradBase>(m, ("ScharrGradient" + suffix).c_str(),
                                   ("Gradient computation using Scharr derivative operator" + suffix +
                                    ".\n\n"
                                    "More accurate than Sobel for small kernels (3x3 only).")
                                       .c_str())
      .def(py::init<IT, IT>(), py::arg("int_lower") = lo, py::arg("int_upper") = hi)
      .def("process", static_cast<void (ScharrGrad::*)(const cv::Mat&)>(&ScharrGrad::process), py::arg("img"),
           py::call_guard<py::gil_scoped_release>())
      .def("magnitude", &ScharrGrad::magnitude)
      .def("direction", &ScharrGrad::direction)
      .def("gx", &ScharrGrad::gx)
      .def("gy", &ScharrGrad::gy)
      .def("magnitude_range", &ScharrGrad::magnitudeRange)
      .def("direction_range", &ScharrGrad::directionRange)
      .def("gradient_range", &ScharrGrad::gradientRange)
      .def("name", &ScharrGrad::name)
      .def("results", &ScharrGrad::results)
      .def("intensity_range", &ScharrGrad::intensityRange);

  // --- PrewittGradient ---
  py::class_<PrewittGrad, GradBase>(m, ("PrewittGradient" + suffix).c_str(),
                                    ("Gradient computation using Prewitt derivative operator" + suffix +
                                     ".\n\n"
                                     "Simple 3x3 averaging derivative.")
                                        .c_str())
      .def(py::init<IT, IT>(), py::arg("int_lower") = lo, py::arg("int_upper") = hi)
      .def("process", static_cast<void (PrewittGrad::*)(const cv::Mat&)>(&PrewittGrad::process), py::arg("img"),
           py::call_guard<py::gil_scoped_release>())
      .def("magnitude", &PrewittGrad::magnitude)
      .def("direction", &PrewittGrad::direction)
      .def("gx", &PrewittGrad::gx)
      .def("gy", &PrewittGrad::gy)
      .def("magnitude_range", &PrewittGrad::magnitudeRange)
      .def("direction_range", &PrewittGrad::directionRange)
      .def("gradient_range", &PrewittGrad::gradientRange)
      .def("name", &PrewittGrad::name)
      .def("results", &PrewittGrad::results)
      .def("intensity_range", &PrewittGrad::intensityRange);
}

// ============================================================================
// Convenience preset binder
// ============================================================================

template <class IT, class GT, class MT, class DT, class LT>
void bind_filter_preset(py::module_& m, const std::string& suffix) {
  bind_filter_interface<IT>(m, suffix);
  bind_gradient_interface<IT, GT, MT, DT>(m, suffix);
  bind_laplace_interface<IT, LT>(m, suffix);
  bind_derivative_gradient<IT, GT, MT, DT>(m, suffix);
}

// ============================================================================
// Explicit template instantiations for supported presets
// ============================================================================

// Default: 8-bit unsigned (uchar) — suffix ""
template void bind_filter_interface<uchar>(py::module_&, const std::string&);
template void bind_gradient_interface<uchar, short, float, float>(py::module_&, const std::string&);
template void bind_laplace_interface<uchar, int>(py::module_&, const std::string&);
template void bind_derivative_gradient<uchar, short, float, float>(py::module_&, const std::string&);
template void bind_filter_preset<uchar, short, float, float, int>(py::module_&, const std::string&);

// 16-bit unsigned (ushort) — suffix "_16u"
template void bind_filter_interface<ushort>(py::module_&, const std::string&);
template void bind_gradient_interface<ushort, float, float, float>(py::module_&, const std::string&);
template void bind_laplace_interface<ushort, int>(py::module_&, const std::string&);
template void bind_derivative_gradient<ushort, float, float, float>(py::module_&, const std::string&);
template void bind_filter_preset<ushort, float, float, float, int>(py::module_&, const std::string&);

// Float (32-bit) — suffix "_f32"
template void bind_filter_interface<float>(py::module_&, const std::string&);
template void bind_gradient_interface<float, float, float, float>(py::module_&, const std::string&);
template void bind_laplace_interface<float, float>(py::module_&, const std::string&);
template void bind_derivative_gradient<float, float, float, float>(py::module_&, const std::string&);
template void bind_filter_preset<float, float, float, float, float>(py::module_&, const std::string&);

// Double (64-bit) — suffix "_f64"
template void bind_filter_interface<double>(py::module_&, const std::string&);
template void bind_gradient_interface<double, double, double, double>(py::module_&, const std::string&);
template void bind_laplace_interface<double, double>(py::module_&, const std::string&);
template void bind_derivative_gradient<double, double, double, double>(py::module_&, const std::string&);
template void bind_filter_preset<double, double, double, double, double>(py::module_&, const std::string&);

}  // namespace python
}  // namespace lsfm
