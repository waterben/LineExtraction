//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file calibrate.hpp
/// @brief Measure where the GPU gradient, frequency operators, line descriptors, line filters, line matchers,
/// matcher and line chain detector beat the CPU on this machine and write the file the policy reads.

#pragma once

#include <gpu/backend.hpp>
#include <gpu/calibration.hpp>
#include <gpu/frequency.hpp>
#include <gpu/gradient.hpp>
#include <gpu/lbd.hpp>
#include <gpu/line_filter.hpp>
#include <gpu/line_matcher.hpp>
#include <gpu/lr_descriptor.hpp>
#include <opencv2/core.hpp>

#include <cstdint>
#include <functional>
#include <iosfwd>
#include <optional>
#include <string>
#include <variant>
#include <vector>

namespace lsfm {

/// @brief The number of values of the descriptors matching is timed with: those of an LBD descriptor.
constexpr int kCalibrationDescriptorSize = 72;

/// @brief The nearest candidates per query matching is timed with, `MatcherSpec::k`.
constexpr int kCalibrationNeighbors = 2;

/// @brief The width of the images the line descriptors, filters and matchers are timed for; a descriptor also
/// uploads images of it, which the policy does not see.
constexpr int kCalibrationLineImageWidth = 1920;

/// @brief The height of those images.
constexpr int kCalibrationLineImageHeight = 1080;

/// @brief One frequency-domain operator to time: the quadrature filter or a phase congruency operator.
using FrequencyCalibrationSpec = std::variant<QuadratureLgfSpec, PhaseCongruencySpec>;

/// @brief The operation name of the policy and of the calibration for a frequency-domain operator.
/// @param spec The operator.
/// @return The name `frequency_operation` gives for the spec it holds.
[[nodiscard]] std::string frequency_operation(const FrequencyCalibrationSpec& spec);

/// @brief One switched edge source to time, with its default options.
enum class EdgeCalibrationSpec : std::uint8_t {
  kSobel,   ///< @brief `SwitchedSobelEdgeSource<float>`, the source the line detectors use by default
  kScharr,  ///< @brief The same with a Scharr derivative
  kLaplace  ///< @brief `SwitchedLaplaceEdgeSource<float>`, the zero crossings of `LaplaceSimple` beside a 3x3 Sobel
};

/// @brief The operation name of the policy and of the calibration for an edge source.
/// @param spec The edge source.
/// @return What `operation` of the source gives, such as `edges.sobel.3`.
[[nodiscard]] std::string edge_operation(EdgeCalibrationSpec spec);

/// @brief What to measure and how often.
struct CalibrationRequest {
  std::vector<GradientSpec> specs{};  ///< @brief The gradients to time; empty means `default_calibration_specs()`
  std::vector<cv::Size> sizes{};      ///< @brief The image sizes to time; empty means `default_calibration_sizes()`
  int repetitions = 9;                ///< @brief Timed runs of each size and count; the median is kept
  int device = 0;                     ///< @brief The CUDA device to measure
  /// @brief The frequency operators to time; empty means `default_frequency_calibration_specs()`
  std::vector<FrequencyCalibrationSpec> frequency_specs{};
  /// @brief The descriptor counts to time matching at, each as many queries as candidates, the line descriptors, each
  /// as many lines, and the line filters and matchers, each as many lines per side; empty means
  /// `default_matching_counts()`
  std::vector<int> counts{};
  /// @brief The edge sources to time; empty means `default_edge_calibration_specs()`
  std::vector<EdgeCalibrationSpec> edge_specs{};
};

/// @brief The gradients the command times by default: Sobel 3 and 7, Scharr, and Gaussian 7.
/// @return The specs.
[[nodiscard]] std::vector<GradientSpec> default_calibration_specs();

/// @brief The frequency operators the command times by default: the quadrature filter, `pc_lgf` and `pc_sqf`, each
/// with its default parameters.
/// @return The specs.
[[nodiscard]] std::vector<FrequencyCalibrationSpec> default_frequency_calibration_specs();

/// @brief The edge sources the command times by default: Sobel, Scharr and Laplace.
/// @return The specs.
[[nodiscard]] std::vector<EdgeCalibrationSpec> default_edge_calibration_specs();

/// @brief The image sizes the command times by default, from 160x120 (0.02 MP) to 4K, so a GPU that wins from a few
/// tens of thousands of pixels has its crossover inside the sweep.
/// @return Nine sizes in ascending order of pixels.
[[nodiscard]] std::vector<cv::Size> default_calibration_sizes();

/// @brief The descriptor counts the command times matching, the line descriptors, filters and matchers at by
/// default, from 50 (2500 pairs) to 4000, which is 16 million pairs and 256 MB in the CPU matcher.
/// @return Seven counts in ascending order.
[[nodiscard]] std::vector<int> default_matching_counts();

/// @brief Where the timings and the device come from, so a test can supply both.
struct CalibrationHost {
  /// @brief Reads a CUDA device by index; empty when there is none.
  std::function<std::optional<CudaDevice>(int)> device{};
  /// @brief Times one gradient on one image size: the CPU and the GPU path, in milliseconds, with the copies.
  std::function<CalibrationSample(const GradientSpec&, const cv::Size&, int repetitions, int device)> time{};
  /// @brief Times one frequency operator on one image size, as `time` does a gradient.
  std::function<CalibrationSample(const FrequencyCalibrationSpec&, const cv::Size&, int repetitions, int device)>
      time_frequency{};
  /// @brief Times matching `count` queries against `count` candidates of `descriptor_size` values: the CPU and the GPU
  /// path, in milliseconds, with the copies; the sample's `pixels` is the number of pairs, `count` times `count`.
  std::function<CalibrationSample(int descriptor_size, int count, int repetitions, int device)> time_matching{};
  /// @brief Times the LBD descriptors of `count` lines: the CPU and the GPU path, in milliseconds, with the copies; the
  /// sample's `pixels` is the number of pixels the descriptors sample.
  std::function<CalibrationSample(const LbdSpec&, int count, int repetitions, int device)> time_lbd{};
  /// @brief Times the left-right descriptors of `count` lines, as `time_lbd` does the LBD ones; the sample's `pixels`
  /// is the number of positions the descriptors sample.
  std::function<CalibrationSample(const LrSpec&, int count, int repetitions, int device)> time_lr{};
  /// @brief Times the stereo filter of `count` left and as many right lines, as `time_lbd` does the LBD descriptors;
  /// the sample's `pixels` is the number of pairs, `count` times `count`.
  std::function<CalibrationSample(const StereoFilterSpec&, int count, int repetitions, int device)>
      time_stereo_filter{};
  /// @brief Times the motion filter of the lines of two frames in the same way.
  std::function<CalibrationSample(const MotionFilterSpec&, int count, int repetitions, int device)>
      time_motion_filter{};
  /// @brief Times the stereo matcher of `count` left and as many right lines from their images, with the sample's
  /// `pixels` as the filters have it.
  std::function<CalibrationSample(const StereoMatcherSpec&, int count, int repetitions, int device)>
      time_stereo_matcher{};
  /// @brief Times the motion matcher of the lines of two frames in the same way.
  std::function<CalibrationSample(const MotionMatcherSpec&, int count, int repetitions, int device)>
      time_motion_matcher{};
  /// @brief Times one edge source on one image size, as `time` does a gradient.
  std::function<CalibrationSample(EdgeCalibrationSpec, const cv::Size&, int repetitions, int device)> time_edges{};
  /// @brief Times the line chain detector on one image size, as `time` does a gradient.
  std::function<CalibrationSample(const cv::Size&, int repetitions, int device)> time_lsd_chains{};
};

/// @brief The host of this machine: its CUDA devices, and timings of `SwitchedGradient`, `SwitchedQuadratureLgf`,
/// `SwitchedPhaseCongruency`, `SwitchedEdgeSource`, `SwitchedLbd`, `SwitchedLrDescriptor`, `SwitchedStereoLineFilter`,
/// `SwitchedMotionLineFilter`, `SwitchedStereoLineMatcher`, `SwitchedMotionLineMatcher`, `SwitchedMatcher` and
/// `LsdChains` in mode cpu and mode cuda.
/// @return The host. Its timers run two warm-up passes before the timed ones, and time each pass from the upload
/// to the last download of every result, so it is what a caller with a host image or host descriptors pays. The
/// matching timer draws random descriptors of unit length from a fixed seed and asks for `kCalibrationNeighbors`
/// neighbors. The LBD timer draws `short` gradient images of `kCalibrationLineImageWidth` by
/// `kCalibrationLineImageHeight` pixels and lines of 20 to 180 pixels in them from a fixed seed; the left-right timer
/// draws the same and a `uchar` image, and the timers of the line filters two sets of such lines. The timers of the
/// line matchers take two views of one scene with the same lines, so that every line has a partner. The timer of the
/// edge sources reads what a line detector needs: the direction map, the seeds and the squared magnitude. The timer of
/// the line chain detector draws strokes of random gray, one per 4000 pixels, under weak noise from a fixed seed, and
/// takes the detector's default settings; both paths then find lines, as in the image of a camera. The timers throw
/// `std::runtime_error` when a pass of the GPU path did not run on the device.
[[nodiscard]] CalibrationHost machine_calibration_host();

/// @brief Time each gradient at each size and build the calibration of the device.
/// @param request What to measure.
/// @param host The device and the timer.
/// @return A calibration of the device, with one operation per gradient, named as `gradient_operation` names it.
/// @throws std::runtime_error When the host has no device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` is below 1, a size has no pixels, two sizes have the same
/// number of pixels, or the host has no timer for gradients; nothing is timed then.
/// An exception of the host's timer is passed on.
[[nodiscard]] Calibration calibrate_gradient(const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time each frequency operator at each size and add them to the calibration of the device.
/// @param calibration A calibration of the device at `request.device`; it gains one operation per operator, named as
/// `frequency_operation` names it, and is left unchanged when the function throws.
/// @param request What to measure; `specs` is not read.
/// @param host The device and the timer.
/// @throws std::runtime_error When the host has no device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` is below 1, a size has no pixels, two sizes have the same
/// number of pixels, the host has no timer for frequency operators, or the calibration is of another device; nothing is
/// timed then. An exception of the host's timer is passed on.
void calibrate_frequency(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time each edge source at each size and add them to the calibration of the device.
/// @param calibration A calibration of the device at `request.device`; it gains one operation per edge source, named as
/// `edge_operation` names it, and is left unchanged when the function throws.
/// @param request What to measure: its edge sources, sizes, repetitions and device.
/// @param host The device and the timer.
/// @throws std::runtime_error When the host has no device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` is below 1, a size has no pixels, two sizes have the same
/// number of pixels, the host has no timer for edge sources, or the calibration is of another device; nothing is timed
/// then. An exception of the host's timer is passed on.
void calibrate_edges(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time matching at each descriptor count and build the calibration of the device.
///
/// The descriptors have `kCalibrationDescriptorSize` values. The sizes of the samples are numbers of descriptor pairs,
/// so the crossover is one too.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the matching timer.
/// @return A calibration of the device with one operation, `matcher_operation(kCalibrationDescriptorSize)`.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, or the host
/// has no timer for matching; nothing is timed then. An exception of the host's timer is passed on.
[[nodiscard]] Calibration calibrate_matching(const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the LBD descriptor at each descriptor count and add it to the calibration of the device.
///
/// The descriptor is that of the default `LbdSpec`. The sizes of the samples are numbers of sampled pixels, so the
/// crossover is one too.
/// @param calibration A calibration of the device at `request.device`; it gains the operation
/// `lbd_operation(LbdSpec())`, and is left unchanged when the function throws.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the LBD timer.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, the host
/// has no timer for the LBD descriptor, or the calibration is of another device; nothing is timed then. An exception of
/// the host's timer is passed on.
void calibrate_lbd(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the left-right descriptor at each descriptor count and add it to the calibration of the device.
///
/// The descriptor is that of the default `LrSpec`. The sizes of the samples are numbers of sampled positions, so the
/// crossover is one too.
/// @param calibration A calibration of the device at `request.device`; it gains the operation `lr_operation()`, and is
/// left unchanged when the function throws.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the left-right timer.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, the host
/// has no timer for the left-right descriptor, or the calibration is of another device; nothing is timed then. An
/// exception of the host's timer is passed on.
void calibrate_lr(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the stereo line filter at each count and add it to the calibration of the device.
///
/// The filter is that of the default `StereoFilterSpec` for images of `kCalibrationLineImageHeight` rows. The sizes of
/// the samples are numbers of line pairs, so the crossover is one too.
/// @param calibration A calibration of the device at `request.device`; it gains the operation
/// `stereo_filter_operation()`, and is left unchanged when the function throws.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the timer of the stereo filter.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, the host
/// has no timer for the stereo filter, or the calibration is of another device; nothing is timed then. An exception of
/// the host's timer is passed on.
void calibrate_stereo_filter(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the motion line filter at each count and add it to the calibration of the device.
///
/// The filter is that of the default `MotionFilterSpec` for images of `kCalibrationLineImageWidth` by
/// `kCalibrationLineImageHeight` pixels. The sizes of the samples are numbers of line pairs, so the crossover is one
/// too.
/// @param calibration A calibration of the device at `request.device`; it gains the operation
/// `motion_filter_operation()`, and is left unchanged when the function throws.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the timer of the motion filter.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, the host
/// has no timer for the motion filter, or the calibration is of another device; nothing is timed then. An exception of
/// the host's timer is passed on.
void calibrate_motion_filter(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the stereo line matcher at each count and add it to the calibration of the device.
///
/// The matcher is that of the default `StereoMatcherSpec` for images of `kCalibrationLineImageHeight` rows. The sizes
/// of the samples are numbers of line pairs, so the crossover is one too.
/// @param calibration A calibration of the device at `request.device`; it gains the operation
/// `stereo_matcher_operation()`, and is left unchanged when the function throws.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the timer of the stereo matcher.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, the host
/// has no timer for the stereo matcher, or the calibration is of another device; nothing is timed then. An exception of
/// the host's timer is passed on.
void calibrate_stereo_matcher(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the motion line matcher at each count and add it to the calibration of the device.
///
/// The matcher is that of the default `MotionMatcherSpec` for images of `kCalibrationLineImageWidth` by
/// `kCalibrationLineImageHeight` pixels. The sizes of the samples are numbers of line pairs, so the crossover is one
/// too.
/// @param calibration A calibration of the device at `request.device`; it gains the operation
/// `motion_matcher_operation()`, and is left unchanged when the function throws.
/// @param request What to measure: its counts, repetitions and device.
/// @param host The device and the timer of the motion matcher.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` or a count is below 1, two counts are the same, the host
/// has no timer for the motion matcher, or the calibration is of another device; nothing is timed then. An exception of
/// the host's timer is passed on.
void calibrate_motion_matcher(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Time the line chain detector at each size and add it to the calibration of the device.
/// @param calibration A calibration of the device at `request.device`; it gains the operation `lsd_chains_operation()`,
/// and is left unchanged when the function throws.
/// @param request What to measure: its sizes, repetitions and device.
/// @param host The device and the timer.
/// @throws std::runtime_error When the host has no usable device at `request.device`; nothing is timed then.
/// @throws std::invalid_argument When `request.repetitions` is below 1, a size has no pixels, two sizes have the same
/// number of pixels, the host has no timer for the line chain detector, or the calibration is of another device;
/// nothing is timed then. An exception of the host's timer is passed on.
void calibrate_lsd_chains(Calibration& calibration, const CalibrationRequest& request, const CalibrationHost& host);

/// @brief Run the `lsfm_gpu_calibrate` command.
///
/// Options: `--device N`, `--out PATH` (default: the path the policy reads), `--repetitions N`, `--sizes WxH,WxH,...`
/// for the gradients, the edge sources, the frequency operators and the line chain detector, and `--counts N,N,...` (1
/// to 20000 each) for matching, the line descriptors, filters and matchers. It prints the crossover of each operation
/// and writes them all to one file, which it replaces. When an edge source, a frequency operator, matching, a line
/// descriptor, a line filter, a line matcher or the line chain detector cannot be timed, it reports that on `err`,
/// still writes the operations it could time, and returns 1. When a gradient cannot be timed, it writes no file.
/// @param args The arguments after the program name.
/// @param out Where the report goes.
/// @param err Where the errors go.
/// @param host The device and the timer.
/// @param lookup Reads the environment, for the default path.
/// @return 0 when every operation was timed and written, 1 on a failure that is reported on `err`, 2 on a usage error.
[[nodiscard]] int run_calibrate_command(const std::vector<std::string>& args,
                                        std::ostream& out,
                                        std::ostream& err,
                                        const CalibrationHost& host,
                                        const EnvironmentLookup& lookup);

}  // namespace lsfm
