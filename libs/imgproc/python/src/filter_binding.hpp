/// @file filter_binding.hpp
/// @brief pybind11 binding declarations for the imgproc filter hierarchy.
///
/// Provides both non-templated bindings (core types shared across all presets)
/// and templated binding functions that can be instantiated for different
/// pixel type combinations (e.g. uint8, uint16, float, double input images).
///
/// ## Preset system
///
/// Each preset is a combination of template parameters defining the full
/// processing pipeline types:
///
///   - IT  – Input image pixel type (uchar, ushort, float, double)
///   - GT  – Gradient / derivative type
///   - MT  – Magnitude type
///   - DT  – Direction type
///   - LT  – Laplacian type
///
/// A string suffix (e.g. "_f32") is appended to every Python class name
/// to disambiguate the preset.  The default (uchar) preset uses an empty
/// suffix so the Python names remain backwards-compatible.
///
/// ## Adding a new preset
///
/// 1. Add explicit template instantiations in filter_binding.cpp.
/// 2. Call bind_filter_preset<IT,GT,MT,DT,LT>(m, "_suffix") in the module.

#pragma once

#include <pybind11/pybind11.h>

#include <string>

namespace py = pybind11;

namespace lsfm {
namespace python {

// ============================================================================
// Non-templated: shared core types (Range, Value, ValueManager, FilterData)
// ============================================================================

/// @brief Bind Range<T> specializations, Value, ValueManager, and FilterData.
/// @param m The pybind11 module to add bindings to
void bind_core_types(py::module_& m);

// ============================================================================
// Non-templated: display mapping
// ============================================================================

/// @brief Bind to_display, which maps a single-channel array to 8 bit.
/// @param m The pybind11 module to add bindings to
void bind_display(py::module_& m);

/// @brief Bind direction_to_display, the gradient direction mapped to 8 bit.
/// @param m The pybind11 module to add bindings to
void bind_direction_to_display(py::module_& m);

/// @brief Bind gradient_arrows and angle_arrows, one arrow per block of a gradient or an angle image.
/// @param m The pybind11 module to add bindings to
void bind_gradient_arrows(py::module_& m);

// ============================================================================
// Templated: filter interface and concrete class bindings
// ============================================================================

/// @brief Bind FilterI<IT> abstract interface with Python-subclassable trampoline.
/// @tparam IT Input image pixel type
/// @param m The pybind11 module
/// @param suffix Python class name suffix (e.g. "" or "_f32")
template <class IT>
void bind_filter_interface(py::module_& m, const std::string& suffix);

/// @brief Bind GradientI<IT,GT,MT,DT> abstract interface with trampoline.
/// @tparam IT Input image pixel type
/// @tparam GT Gradient / derivative type
/// @tparam MT Magnitude type
/// @tparam DT Direction type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class IT, class GT, class MT, class DT>
void bind_gradient_interface(py::module_& m, const std::string& suffix);

/// @brief Bind LaplaceI<IT,LT> abstract interface with trampoline.
/// @tparam IT Input image pixel type
/// @tparam LT Laplacian output type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class IT, class LT>
void bind_laplace_interface(py::module_& m, const std::string& suffix);

/// @brief Bind DerivativeGradient concrete classes (Sobel, color Sobel, Scharr, Prewitt).
/// @tparam IT Input image pixel type
/// @tparam GT Gradient / derivative type
/// @tparam MT Magnitude type
/// @tparam DT Direction type
/// @param m The pybind11 module
/// @param suffix Python class name suffix
template <class IT, class GT, class MT, class DT>
void bind_derivative_gradient(py::module_& m, const std::string& suffix);

/// @brief Convenience: bind all interfaces + concrete classes for one type preset.
///
/// Calls bind_filter_interface, bind_gradient_interface, bind_laplace_interface,
/// and bind_derivative_gradient with the given template parameters and suffix.
///
/// @tparam IT Input image pixel type
/// @tparam GT Gradient / derivative type
/// @tparam MT Magnitude type
/// @tparam DT Direction type
/// @tparam LT Laplacian output type (defaults to int)
/// @param m The pybind11 module
/// @param suffix Python class name suffix (empty for default / uchar preset)
template <class IT, class GT, class MT, class DT, class LT>
void bind_filter_preset(py::module_& m, const std::string& suffix);

// ============================================================================
// Concrete Laplacian filters (laplace_binding.cpp)
// ============================================================================

/// @brief Bind LaplaceSimple<IT,LT> (3x3 Laplacian).
template <class IT, class LT>
void bind_laplace_simple(py::module_& m, const std::string& suffix);

/// @brief Bind LoG<IT,LT> (Laplacian of Gaussian).
template <class IT, class LT>
void bind_log(py::module_& m, const std::string& suffix);

/// @brief Bind LaplaceCV<IT,LT> (OpenCV Laplacian wrapper).
template <class IT, class LT>
void bind_laplace_cv(py::module_& m, const std::string& suffix);

/// @brief Convenience: bind all concrete Laplacian filters for one preset.
template <class IT, class LT>
void bind_laplace_preset(py::module_& m, const std::string& suffix);

// ============================================================================
// ImageOperator hierarchy (image_operator_binding.cpp)
// ============================================================================

/// @brief Bind ImageOperator base and all non-templated concrete operators.
void bind_image_operators(py::module_& m);

/// @brief Bind templated geometric operators (Rotate, Scale, Translate).
template <class T>
void bind_geometric_operators(py::module_& m, const std::string& suffix);

// ============================================================================
// Quadrature filters (quadrature_binding.cpp)
// ============================================================================

/// @brief Bind all four quadrature filter classes for one type preset.
///
/// Registers QuadratureG2, QuadratureLGF, QuadratureS, and QuadratureSF
/// with the given input/float type combination and Python name suffix.
///
/// @tparam IT Input image pixel type (uchar, float, double)
/// @tparam FT Floating‑point type for filter outputs
/// @param m      pybind11 module
/// @param suffix Python class name suffix (e.g. "" or "_f32")
template <class IT, class FT>
void bind_quadrature_preset(py::module_& m, const std::string& suffix);

}  // namespace python
}  // namespace lsfm
