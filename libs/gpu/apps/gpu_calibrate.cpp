//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file gpu_calibrate.cpp
/// @brief The `lsfm_gpu_calibrate` command: time the gradients, the edge sources, the frequency operators, the line
/// descriptors, the line filters, the line matchers, matching and the line chain detector on the CPU and the GPU and
/// write the calibration.

#include <gpu/calibrate.hpp>
#include <gpu/environment.hpp>

#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
  const std::vector<std::string> args(argv + 1, argv + argc);
  return lsfm::run_calibrate_command(args, std::cout, std::cerr, lsfm::machine_calibration_host(),
                                     lsfm::process_environment());
}
