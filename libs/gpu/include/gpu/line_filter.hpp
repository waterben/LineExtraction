//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file line_filter.hpp
/// @brief The candidate pairs of the stereo and of the motion line filter, chosen on the CPU or on a CUDA device, as
/// the backend policy decides per call.

#pragma once

#include <geometry/line.hpp>
#include <gpu/backend.hpp>
#include <lfd/FeatureFilter.hpp>

#include <memory>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Candidate pairs of two sets of lines: `queryIdx` in the first set, `matchIdx` in the second, no distance yet.
///
/// `FmBruteForce::trainMatches` takes such a list and computes the distances of the lines' descriptors.
using LinePairs = std::vector<DescriptorMatch<float>>;

/// @brief The settings of a stereo line filter, as `StereoLineFilter` of `lib_lfd` takes them.
struct StereoFilterSpec {
  int height = 0;                  ///< @brief The height of the images in pixels, at least 1
  float max_disparity = 10000.0F;  ///< @brief The largest disparity of the lines' middles in pixels
  float angle_th = 45.0F;          ///< @brief The largest difference of the directions in degrees, more than 0
  /// @brief The overlap in y the pair needs, as a part of the height of one of its lines: more than 0, at most 1
  float min_y_overlap = 0.5F;
};

/// @brief The settings of a motion line filter, as `MotionLineFilter` of `lib_lfd` takes them.
///
/// Its grid of bins limits the distance of two lines as well.
struct MotionFilterSpec {
  int width = 0;          ///< @brief The width of the images in pixels, at least 1
  int height = 0;         ///< @brief The height of the images in pixels, at least 1
  float angle_th = 5.0F;  ///< @brief The largest difference of the directions in degrees
  /// @brief The largest distance in pixels, 0 for no limit: a pair whose start points and whose end points are both
  /// farther apart after the movement is not kept
  float max_distance = 200.0F;
};

/// @brief The operation name a switched stereo line filter asks the policy about.
/// @return `filter.stereo`.
[[nodiscard]] std::string stereo_filter_operation();

/// @brief The operation name a switched motion line filter asks the policy about.
/// @return `filter.motion`.
[[nodiscard]] std::string motion_filter_operation();

/// @brief The candidate pairs of the lines of a rectified stereo image pair, chosen where the backend policy says.
///
/// The pairs are those `StereoLineFilter<float>::create`, called with match counts, gives, sorted by the left and then
/// by the right line. The policy is asked with the number of pairs, the product of the two line counts, as its size. A
/// call without a pair runs on the CPU in every mode, and so does every call of a build without CUDA. A device tests
/// every pair with operations that round as the CPU's do, so its list is the CPU's, given a CPU build that fuses no
/// multiplication and addition, which is the default on x86-64. Where the device fails, the call runs on the CPU and
/// the reason says so.
class SwitchedStereoLineFilter {
 public:
  /// @brief Create a filter that decides per call with the policy and this machine's context.
  /// @param spec The settings.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedStereoLineFilter(const StereoFilterSpec& spec, const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a filter that decides with a given context, which tests and the calibration use.
  /// @param spec The settings.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the filter.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  SwitchedStereoLineFilter(const StereoFilterSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the filter and the state it holds.
  ~SwitchedStereoLineFilter();

  /// @brief A filter holds the state of its last call and is not copyable.
  SwitchedStereoLineFilter(const SwitchedStereoLineFilter&) = delete;

  /// @brief A filter holds the state of its last call and is not assignable.
  /// @return The filter assigned to; the function is deleted.
  SwitchedStereoLineFilter& operator=(const SwitchedStereoLineFilter&) = delete;

  /// @brief Choose the candidate pairs of two sets of lines.
  /// @param left The lines of the left image.
  /// @param right The lines of the right image.
  /// @return The pairs, `pairs()`.
  /// @throws std::invalid_argument When a line is not finite or reaches beyond 2^24 pixels from the origin.
  const LinePairs& candidates(const std::vector<LineSegment2f>& left, const std::vector<LineSegment2f>& right);

  /// @brief The pairs of the last `candidates`.
  /// @return The list, empty before the first call; the next call replaces it.
  [[nodiscard]] const LinePairs& pairs() const;

  /// @brief The backend of the last `candidates`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last `candidates` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The settings.
  /// @return The spec it was created with.
  [[nodiscard]] const StereoFilterSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

/// @brief The candidate pairs of the lines of two frames of a video, chosen where the backend policy says.
///
/// The pairs are those `MotionLineFilter<float>::create` gives, sorted by the line of the new and then by that of the
/// previous frame. All that `SwitchedStereoLineFilter` says of the policy, the device and its failure holds here too.
class SwitchedMotionLineFilter {
 public:
  /// @brief Create a filter that decides per call with the policy and this machine's context.
  /// @param spec The settings.
  /// @param policy What the caller asks for; the default is mode auto with the default threshold.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  /// @throws std::runtime_error When `BackendContext::detect` does, for a calibration file that cannot be read.
  explicit SwitchedMotionLineFilter(const MotionFilterSpec& spec, const BackendPolicy& policy = BackendPolicy());

  /// @brief Create a filter that decides with a given context, which tests and the calibration use.
  /// @param spec The settings.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the filter.
  /// @throws std::invalid_argument When a value of `spec` is outside its range or not finite.
  SwitchedMotionLineFilter(const MotionFilterSpec& spec, const BackendPolicy& policy, const BackendContext& context);

  /// @brief Destroy the filter and the state it holds.
  ~SwitchedMotionLineFilter();

  /// @brief A filter holds the state of its last call and is not copyable.
  SwitchedMotionLineFilter(const SwitchedMotionLineFilter&) = delete;

  /// @brief A filter holds the state of its last call and is not assignable.
  /// @return The filter assigned to; the function is deleted.
  SwitchedMotionLineFilter& operator=(const SwitchedMotionLineFilter&) = delete;

  /// @brief Choose the candidate pairs of the lines of two frames.
  /// @param current The lines of the new frame.
  /// @param previous The lines of the previous frame.
  /// @param movement The movement of the image from the previous frame to the new one, in pixels.
  /// @return The pairs, `pairs()`.
  /// @throws std::invalid_argument When the movement or a line is not finite, a line reaches beyond 2^24 pixels from
  /// the origin, a line of the new frame reaches beyond 4096 bins, 341 times the image size, or a line of the previous
  /// frame leaves the grid of bins after the movement, where `MotionLineFilter` has no result. The grid ends at 12/11
  /// of the width and of the height, and coordinates below 0 count as 0. `MotionLineFilter` also rounds the last cell
  /// of a few lines out of the grid: lines in its top row whose right end lies on the edge of a column, a multiple of
  /// 1/11 of the width.
  const LinePairs& candidates(const std::vector<LineSegment2f>& current,
                              const std::vector<LineSegment2f>& previous,
                              const Vec2f& movement);

  /// @brief The pairs of the last `candidates`.
  /// @return The list, empty before the first call; the next call replaces it.
  [[nodiscard]] const LinePairs& pairs() const;

  /// @brief The backend of the last `candidates`.
  /// @return The CPU before the first call.
  [[nodiscard]] Backend backend() const;

  /// @brief The choice of the last `candidates` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief The settings.
  /// @return The spec it was created with.
  [[nodiscard]] const MotionFilterSpec& spec() const;

 private:
  struct Impl;                  ///< @brief The policy, the context and the last result
  std::unique_ptr<Impl> impl_;  ///< @brief Owns what the header keeps out of sight
};

}  // namespace lsfm
