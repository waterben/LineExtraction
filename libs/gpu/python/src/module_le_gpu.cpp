/// @file module_le_gpu.cpp
/// @brief PYBIND11_MODULE entry point for le_gpu.

#include "gpu_binding.hpp"
#include <pybind11/pybind11.h>

PYBIND11_MODULE(le_gpu, m) {
  // Registers LineSegment, which the line descriptors, filters and matchers take.
  pybind11::module_::import("le_geometry");
  // Registers EdgeSourceI, the base of the switched edge sources.
  pybind11::module_::import("le_edge");
  // Registers LsdBase, the base of the line chain detector.
  pybind11::module_::import("le_lsd");

  m.doc() =
      "LineExtraction runtime switch between the CPU and CUDA.\n\n"
      "A BackendPolicy (mode auto, cpu or cuda, min_pixels, device) and\n"
      "choose_backend decide where one piece of work runs; a Calibration\n"
      "replaces the default threshold with a crossover measured on the device.\n"
      "SwitchedGradient, SwitchedQuadratureLgf and SwitchedPhaseCongruency are\n"
      "operators that follow that choice for each image, and\n"
      "SwitchedEdgeSourceSobel, SwitchedEdgeSourceScharr and\n"
      "SwitchedEdgeSourceLaplace edge sources of le_edge that do; SwitchedLbd,\n"
      "SwitchedLrDescriptor and SwitchedMatcher compute and match line\n"
      "descriptors per call, and SwitchedStereoLineFilter and\n"
      "SwitchedMotionLineFilter choose the pairs of lines to match.\n"
      "SwitchedStereoLineMatcher and SwitchedMotionLineMatcher do all of it for\n"
      "the lines of two images.\n"
      "LsdChains is a line detector, a le_lsd.LsdBase, that runs where the\n"
      "policy says from the image to the segments, and LineStream detects the\n"
      "same lines frame after frame in the background.\n"
      "In a build without CUDA the GPU is never available.";
  lsfm::python::bind_gpu(m);
}
