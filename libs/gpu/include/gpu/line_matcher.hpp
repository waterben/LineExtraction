//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_matcher.hpp
/// @brief The stereo and the motion line matcher, run from the candidate pairs to the check of both directions on the
/// CPU or on a CUDA device, as the backend policy decides per call.

#pragma once

#include <geometry/line.hpp>
#include <gpu/backend.hpp>
#include <gpu/line_filter.hpp>
#include <gpu/lr_descriptor.hpp>
#include <opencv2/core/core.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Matches of two sets of lines: `queryIdx` in the first set, `matchIdx` in the second and the distance of
/// their descriptors.
using LineMatches = LinePairs;

/// @brief The settings of a stereo line matcher, with the defaults of `StereoLineMatcher` of `lib_lfd`.
struct StereoMatcherSpec {
  /// @brief Which pairs are compared; its height has to be set, and its largest difference of the directions is 5
  /// degrees here
  StereoFilterSpec filter{0, 10000.0F, 5.0F, 0.5F};
  LrSpec descriptor{};        ///< @brief Where the descriptors sample
  float max_distance = 0.0F;  ///< @brief The largest distance of two descriptors that match, 0 for no limit
};

/// @brief The settings of a motion line matcher, with the defaults of `MotionLineMatcher` of `lib_lfd`.
struct MotionMatcherSpec {
  /// @brief Which pairs are compared; its image size has to be set, and its largest distance is 1000 pixels here
  MotionFilterSpec filter{0, 0, 5.0F, 1000.0F};
  LrSpec descriptor{};  ///< @brief Where the descriptors sample
};

/// @brief What the descriptors of the lines of an image sample, as `SwitchedLrDescriptor::describe` takes it.
struct LineImages {
  cv::Mat gx{};   ///< @brief The gradient in x, `CV_16SC1` or `CV_32FC1`
  cv::Mat gy{};   ///< @brief The gradient in y, with the type and size of `gx`
  cv::Mat img{};  ///< @brief The image, of the same size: `CV_8UC1` with `CV_16SC1` gradients, else `CV_32FC1`
};

/// @brief The operation name a switched stereo line matcher asks the policy about.
/// @return `match.stereo`.
[[nodiscard]] std::string stereo_matcher_operation();

/// @brief The operation name a switched motion line matcher asks the policy about.
/// @return `match.motion`.
[[nodiscard]] std::string motion_matcher_operation();

/// @brief Matches the lines of a rectified stereo image pair where the backend policy says.
///
/// A match is a pair `StereoLineFilter` keeps whose lines are each other's nearest by the distance of their left-right
/// descriptors: the matches of `StereoLineMatcher<float>` without its `k` and radius, sorted by the left line. Of
/// candidates at the same distance the one with the smallest index is the nearest, and a pair whose distance is not a
/// number is left out; `StereoLineMatcher` leaves both open. Its distances can differ from these in their last bits,
/// since OpenCV sums them in an order that depends on the processor.
///
/// The policy is asked once per call with the number of pairs, the product of the two line counts, as its size. A call
/// without a pair runs on the CPU in every mode, and so does every call of a build without CUDA. On a device the pairs,
/// the descriptors and the distances never leave it: the host gets the nearest candidate of each line. The matches and
/// their distances equal the CPU's to the last bit where the CPU code fuses no multiplication and addition, as a build
/// for baseline x86-64 does not. Where the device fails, the call runs on the CPU and the reason says so.
class SwitchedStereoLineMatcher {
 public:
  /// @brief Create a matcher that decides per call with the policy and this machine's context.
  /// @param spec The settings.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedStereoLineMatcher(const StereoMatcherSpec& spec, const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a matcher that decides with a given context, which tests and the calibration use.
  /// @param spec The settings.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the matcher.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  SwitchedStereoLineMatcher(const StereoMatcherSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the matcher and the state it holds.
  ~SwitchedStereoLineMatcher();

  /// @brief A matcher holds the state of its last call and is not copyable.
  SwitchedStereoLineMatcher(const SwitchedStereoLineMatcher&) = delete;

  /// @brief A matcher holds the state of its last call and is not assignable.
  /// @return The matcher assigned to; the function is deleted.
  SwitchedStereoLineMatcher& operator=(const SwitchedStereoLineMatcher&) = delete;

  /// @brief Match the lines of two images.
  /// @param left_images The gradients and the image of the left side; without a left line they may be empty.
  /// @param left The lines of the left image.
  /// @param right_images Those of the right side, which may differ in type and size.
  /// @param right The lines of the right image.
  /// @return The matches, `matches()`.
  /// @throws std::invalid_argument When `SwitchedLrDescriptor::describe` refuses the images or a line of a side.
  const LineMatches& match(const LineImages& left_images,
                           const std::vector<LineSegment2f>& left,
                           const LineImages& right_images,
                           const std::vector<LineSegment2f>& right);

  /// @brief Match lines whose descriptors are known.
  /// @param left_descriptors The descriptors of the left lines, one `CV_32FC1` row of `SwitchedLrDescriptor::kValues`
  /// values per line; without a line the matrix may be empty.
  /// @param left The lines of the left image.
  /// @param right_descriptors Those of the right lines.
  /// @param right The lines of the right image.
  /// @return The matches, `matches()`.
  /// @throws std::invalid_argument When a matrix is not of that form, or `SwitchedStereoLineFilter::candidates` refuses
  /// a line.
  const LineMatches& match_descriptors(const cv::Mat& left_descriptors,
                                       const std::vector<LineSegment2f>& left,
                                       const cv::Mat& right_descriptors,
                                       const std::vector<LineSegment2f>& right);

  /// @brief The matches of the last call.
  /// @return The list, empty before the first call; the next call replaces it.
  [[nodiscard]] const LineMatches& matches() const;

  /// @brief The backend of the last call.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last call and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The settings.
  /// @return The spec it was created with.
  [[nodiscard]] const StereoMatcherSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

/// @brief Matches the lines of two frames of a video where the backend policy says.
///
/// The matches are those of `MotionLineMatcher<float>` without its `k` and radius: pairs `MotionLineFilter` keeps whose
/// lines are each other's nearest, at a distance of at most the mean that the lines of the previous frame have from
/// their nearest candidates. They are sorted by the line of the new frame. All that `SwitchedStereoLineMatcher` says of
/// equal distances, the policy, the device and its failure holds here too.
class SwitchedMotionLineMatcher {
 public:
  /// @brief Create a matcher that decides per call with the policy and this machine's context.
  /// @param spec The settings.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedMotionLineMatcher(const MotionMatcherSpec& spec, const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a matcher that decides with a given context, which tests and the calibration use.
  /// @param spec The settings.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the matcher.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  SwitchedMotionLineMatcher(const MotionMatcherSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the matcher and the state it holds.
  ~SwitchedMotionLineMatcher();

  /// @brief A matcher holds the state of its last call and is not copyable.
  SwitchedMotionLineMatcher(const SwitchedMotionLineMatcher&) = delete;

  /// @brief A matcher holds the state of its last call and is not assignable.
  /// @return The matcher assigned to; the function is deleted.
  SwitchedMotionLineMatcher& operator=(const SwitchedMotionLineMatcher&) = delete;

  /// @brief Match the lines of two frames.
  /// @param current_images The gradients and the image of the new frame; without a line of it they may be empty.
  /// @param current The lines of the new frame.
  /// @param previous_images Those of the previous frame.
  /// @param previous The lines of the previous frame.
  /// @param movement The movement of the image from the previous frame to the new one, in pixels.
  /// @return The matches, `matches()`.
  /// @throws std::invalid_argument When `SwitchedLrDescriptor::describe` refuses the images or a line of a frame, or
  /// `SwitchedMotionLineFilter::candidates` the movement or a line.
  const LineMatches& match(const LineImages& current_images,
                           const std::vector<LineSegment2f>& current,
                           const LineImages& previous_images,
                           const std::vector<LineSegment2f>& previous,
                           const Vec2f& movement);

  /// @brief Match lines whose descriptors are known, such as those of a previous frame.
  /// @param current_descriptors The descriptors of the lines of the new frame, one `CV_32FC1` row of
  /// `SwitchedLrDescriptor::kValues` values per line; without a line the matrix may be empty.
  /// @param current The lines of the new frame.
  /// @param previous_descriptors Those of the lines of the previous frame.
  /// @param previous The lines of the previous frame.
  /// @param movement The movement of the image from the previous frame to the new one, in pixels.
  /// @return The matches, `matches()`.
  /// @throws std::invalid_argument When a matrix is not of that form, or `SwitchedMotionLineFilter::candidates` refuses
  /// the movement or a line.
  const LineMatches& match_descriptors(const cv::Mat& current_descriptors,
                                       const std::vector<LineSegment2f>& current,
                                       const cv::Mat& previous_descriptors,
                                       const std::vector<LineSegment2f>& previous,
                                       const Vec2f& movement);

  /// @brief The matches of the last call.
  /// @return The list, empty before the first call; the next call replaces it.
  [[nodiscard]] const LineMatches& matches() const;

  /// @brief The backend of the last call.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last call and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The settings.
  /// @return The spec it was created with.
  [[nodiscard]] const MotionMatcherSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
