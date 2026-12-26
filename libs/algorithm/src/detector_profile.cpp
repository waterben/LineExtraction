//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file detector_profile.cpp
/// @brief Implementation of DetectorProfile with per-detector parameter mapping.
///
/// Each map_lsd_*() function translates the 4 intuitive knobs (detail,
/// gap_tolerance, min_length, precision) into concrete detector parameters,
/// starting from the detector's "balanced" preset. Adaptive factors
/// (contrast_factor, noise_factor) scale thresholds.

#include <algorithm/detector_profile.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

namespace lsfm {

// ============================================================================
// Detector name ↔ id conversion
// ============================================================================

static const std::array<std::string, static_cast<size_t>(DetectorId::COUNT)> kDetectorNames = {
    "LsdCC", "LsdCP", "LsdBurns", "LsdFBW", "LsdFGioi", "LsdEDLZ", "LsdEL", "LsdEP", "LsdHoughP"};

std::string detector_id_to_name(DetectorId id) {
  auto idx = static_cast<size_t>(id);
  if (idx >= kDetectorNames.size()) {
    throw std::invalid_argument("Unknown DetectorId: " + std::to_string(idx));
  }
  return kDetectorNames.at(idx);
}

DetectorId detector_name_to_id(const std::string& name) {
  // Case-insensitive comparison
  auto to_lower = [](const std::string& s) {
    std::string r = s;
    std::transform(r.begin(), r.end(), r.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return r;
  };
  std::string lower = to_lower(name);
  for (size_t i = 0; i < kDetectorNames.size(); ++i) {
    if (to_lower(kDetectorNames[i]) == lower) {
      return static_cast<DetectorId>(i);
    }
  }
  throw std::invalid_argument("Unknown detector name: " + name);
}

// ============================================================================
// DetectorProfile construction
// ============================================================================

DetectorProfile::DetectorProfile(double detail, double gap_tolerance, double min_length, double precision)
    : detail_(std::clamp(detail, 0.0, 100.0)),
      gap_tolerance_(std::clamp(gap_tolerance, 0.0, 100.0)),
      min_length_(std::clamp(min_length, 0.0, 100.0)),
      precision_(std::clamp(precision, 0.0, 100.0)) {}

DetectorProfile::DetectorProfile(const ProfileHints& hints)
    : detail_(std::clamp(hints.detail, 0.0, 100.0)),
      gap_tolerance_(std::clamp(hints.gap_tolerance, 0.0, 100.0)),
      min_length_(std::clamp(hints.min_length, 0.0, 100.0)),
      precision_(std::clamp(hints.precision, 0.0, 100.0)),
      contrast_factor_(std::clamp(hints.contrast_factor, 0.1, 2.0)),
      noise_factor_(std::clamp(hints.noise_factor, 0.5, 2.0)) {}

DetectorProfile DetectorProfile::from_image(const cv::Mat& image) {
  auto props = ImageAnalyzer::analyze(image);
  auto hints = props.suggest_profile();
  return DetectorProfile(hints);
}

DetectorProfile DetectorProfile::from_hints(const ProfileHints& hints) { return DetectorProfile(hints); }

// ============================================================================
// Parameter generation
// ============================================================================

ParamConfig DetectorProfile::to_params(DetectorId detector) const {
  switch (detector) {
    case DetectorId::LSD_CC:
      return map_lsd_cc();
    case DetectorId::LSD_CP:
      return map_lsd_cp();
    case DetectorId::LSD_BURNS:
      return map_lsd_burns();
    case DetectorId::LSD_FBW:
      return map_lsd_fbw();
    case DetectorId::LSD_FGIOI:
      return map_lsd_fgioi();
    case DetectorId::LSD_EDLZ:
      return map_lsd_edlz();
    case DetectorId::LSD_EL:
      return map_lsd_el();
    case DetectorId::LSD_EP:
      return map_lsd_ep();
    case DetectorId::LSD_HOUGHP:
      return map_lsd_houghp();
    default:
      throw std::invalid_argument("Unknown DetectorId");
  }
}

ParamConfig DetectorProfile::to_params(const std::string& detector_name) const {
  return to_params(detector_name_to_id(detector_name));
}

void DetectorProfile::apply(ValueManager& vm, DetectorId detector) const { vm.value(to_params(detector)); }

void DetectorProfile::apply(ValueManager& vm, const std::string& detector_name) const {
  apply(vm, detector_name_to_id(detector_name));
}

std::vector<std::string> DetectorProfile::supported_detectors() {
  return {kDetectorNames.begin(), kDetectorNames.end()};
}

// ============================================================================
// Helpers
// ============================================================================

namespace {

/// @brief What a parameter becomes at three positions of a knob.
struct Anchors {
  double at0;    ///< Value with the knob at 0.
  double at50;   ///< Value with the knob in the middle.
  double at100;  ///< Value with the knob at 100.
};

/// @brief Interpolates linearly between the anchors.
double linear(double knob, const Anchors& a) {
  const double t = knob / 50.0;
  return t < 1.0 ? a.at0 + t * (a.at50 - a.at0) : a.at50 + (t - 1.0) * (a.at100 - a.at50);
}

/// @brief Interpolates the logarithm, for thresholds that span several octaves.
double geometric(double knob, const Anchors& a) {
  return std::exp(linear(knob, {std::log(a.at0), std::log(a.at50), std::log(a.at100)}));
}

/// @brief Interpolates linearly and rounds to a whole number.
int whole(double knob, const Anchors& a) { return static_cast<int>(std::lround(linear(knob, a))); }

/// @brief Gradient kernel of a precision: the smallest one, except for the highest quarter.
int kernelSize(double precision) { return precision > 75.0 ? 5 : 3; }

}  // namespace

// ============================================================================
// Mapping tables
// ============================================================================
//
// With all knobs in the middle, a detector gets its "balanced" preset of
// resources/presets/lsd_presets.json, the best F1 of a search on York Urban with
// every line marked; test_lsd_presets.cpp holds the two together. Parameters the
// preset does not name keep the default of the detector there.
//
// Convention, starting from the middle:
//   detail up        lower thresholds, more lines. At 0 they are close to those of
//                    the "fast" preset, at 100 about half as high as in the middle.
//   gap_tolerance up larger gaps are bridged
//   min_length up    short edges are dropped
//   precision up     lines follow their edges more closely
//
// The adaptive factors multiply the thresholds.

ParamConfig DetectorProfile::map_lsd_cc() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.088, 0.028622, 0.015}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.132, 0.053738, 0.027}))),
      NV("edge_min_pixels", Value(whole(min_length_, {5, 23, 56}))),
      NV("edge_max_gap", Value(whole(gap_tolerance_, {0, 4, 10}))),
      NV("split_error_distance", Value(linear(precision_, {6, 3.943046, 1}))),
  };
}

ParamConfig DetectorProfile::map_lsd_cp() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.08, 0.017983, 0.009}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.137, 0.089394, 0.045}))),
      NV("edge_min_pixels", Value(whole(min_length_, {3, 19, 68}))),
      NV("edge_max_gap", Value(whole(gap_tolerance_, {0, 4, 8}))),
      NV("split_error_distance", Value(linear(precision_, {5, 2.330881, 1}))),
      NV("edge_pattern_tolerance", Value(whole(precision_, {8, 3, 1}))),
  };
}

ParamConfig DetectorProfile::map_lsd_burns() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.087, 0.03124, 0.015}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.182, 0.056744, 0.028}))),
      NV("edge_min_pixels", Value(whole(min_length_, {4, 46, 144}))),
      NV("edge_partitions", Value(whole(precision_, {4, 6, 16}))),
  };
}

ParamConfig DetectorProfile::map_lsd_fbw() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.134, 0.034646, 0.017}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.149, 0.048581, 0.025}))),
      NV("edge_min_pixels", Value(whole(min_length_, {4, 39, 130}))),
      NV("angle_th", Value(linear(precision_, {40, 26.245251, 10}))),
  };
}

ParamConfig DetectorProfile::map_lsd_fgioi() const {
  // FGioi has a gradient of its own and no edge thresholds. It ignores gradients
  // below a multiple of quant_error, and has no length either: the number of
  // false alarms, 10^-log_eps, falls with the length of a line.
  const double scale = contrast_factor_ * noise_factor_;
  const double log_eps = linear(detail_, {15, 3.826773, -5}) + linear(min_length_, {-20, 0, 40});
  return {
      NV("quant_error", Value(scale * geometric(detail_, {8.8, 6.531897, 3.3}))),
      NV("angle_th", Value(linear(precision_, {60, 49.509909, 22.5}))),
      NV("density_th", Value(linear(precision_, {0.1, 0.383489, 0.7}))),
      NV("log_eps", Value(log_eps)),
      NV("bins", Value(whole(precision_, {512, 1939, 2048}))),
  };
}

ParamConfig DetectorProfile::map_lsd_edlz() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_th", Value(scale * geometric(detail_, {147, 25.703033, 13}))),
      NV("anchor_th", Value(scale * geometric(detail_, {18, 10.874762, 5.4}))),
      NV("scan_int", Value(whole(gap_tolerance_, {1, 2, 3}))),
      NV("min_len", Value(whole(min_length_, {5, 15, 46}))),
      NV("fit_error", Value(linear(precision_, {4, 1.947199, 0.8}))),
      NV("validate", Value(detail_ < 100.0)),
  };
}

ParamConfig DetectorProfile::map_lsd_el() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.137, 0.02247, 0.011}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.143, 0.074833, 0.037}))),
      NV("edge_min_pixels", Value(whole(min_length_, {5, 75, 160}))),
      NV("edge_max_gap", Value(whole(gap_tolerance_, {0, 3, 8}))),
      NV("split_error_distance", Value(linear(precision_, {10, 4.17893, 1}))),
      NV("split_min_length", Value(whole(min_length_, {2, 5, 20}))),
      NV("nfa_precision", Value(linear(precision_, {0.25, 0.125, 0.0625}))),
  };
}

ParamConfig DetectorProfile::map_lsd_ep() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.077, 0.03084, 0.015}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.18, 0.049053, 0.025}))),
      NV("edge_min_pixels", Value(whole(min_length_, {4, 65, 160}))),
      NV("edge_max_gap", Value(whole(gap_tolerance_, {0, 3, 8}))),
      NV("split_error_distance", Value(linear(precision_, {15, 6.735744, 1}))),
      NV("split_min_length", Value(whole(min_length_, {2, 5, 20}))),
      NV("edge_pat_tol", Value(whole(precision_, {5, 2, 0}))),
  };
}

ParamConfig DetectorProfile::map_lsd_houghp() const {
  const double scale = contrast_factor_ * noise_factor_;
  return {
      NV("grad_kernel_size", Value(kernelSize(precision_))),
      NV("nms_th_low", Value(scale * geometric(detail_, {0.12, 0.096214, 0.048}))),
      NV("nms_th_high", Value(scale * geometric(detail_, {0.208, 0.147737, 0.074}))),
      NV("hough_rho", Value(linear(precision_, {2, 0.738925, 0.5}))),
      NV("hough_theta", Value(linear(precision_, {CV_PI / 90.0, CV_PI / 180.0, CV_PI / 360.0}))),
      NV("hough_vote_th", Value(whole(detail_, {66, 54, 15}))),
      NV("edge_min_len", Value(linear(min_length_, {4, 8.561761, 30}))),
      NV("edge_max_gap", Value(linear(gap_tolerance_, {0, 9.500512, 20}))),
  };
}

}  // namespace lsfm
