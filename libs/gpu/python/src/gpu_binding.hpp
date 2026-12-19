/// @file gpu_binding.hpp
/// @brief Python bindings of lib_gpu: the backend policy, the choice and the calibration.

#pragma once

#include <pybind11/pybind11.h>

namespace lsfm {
namespace python {

/// @brief Register the backend policy, the choice, the CUDA device probe and the calibration in a module.
/// @param m The module.
void bind_gpu(pybind11::module_& m);

}  // namespace python
}  // namespace lsfm
