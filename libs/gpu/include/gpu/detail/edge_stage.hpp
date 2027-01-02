//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file edge_stage.hpp
/// @brief The part of the switched edge source that does not depend on the CPU source's type.

#pragma once

#include <gpu/backend.hpp>
#include <opencv2/core.hpp>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace lsfm {
namespace detail {

/// @brief The settings that only an edge source of zero crossings has.
struct CrossingRequest {
  std::string laplace{};         ///< @brief The name of the Laplacian, for the operation name
  cv::Mat kernel{};              ///< @brief Its square 2-D kernel, integral values
  bool along_gradient = false;   ///< @brief Search along the gradient, else at the right and the lower neighbor
  bool nearest = true;           ///< @brief Mark the pixel nearer to zero, else the one the crossing was found from
  bool single_precision = true;  ///< @brief Whether the CPU source computes quotients in `float`, else in `double`
};

/// @brief The current settings of a CPU edge source, as the device path needs them.
struct EdgeRequest {
  std::string derivative{};     ///< @brief The name of the derivative, for the operation name
  cv::Mat derivative_kernel{};  ///< @brief The derivative's 1-D derivative kernel
  cv::Mat smoothing_kernel{};   ///< @brief The derivative's 1-D smoothing kernel
  bool use_direction = false;   ///< @brief True when the source looks for edges with the direction image
  int low = 0;                  ///< @brief The lower threshold of the squared magnitude or of the crossing
  int high = 0;                 ///< @brief The upper threshold of the same
  int border = 1;               ///< @brief The width of the frame without edges; below 1 it acts as 1
  int directions = 8;           ///< @brief The directions of the direction map, 8 or 4
  std::optional<CrossingRequest> crossing{};  ///< @brief Set for zero crossings instead of a suppression
};

/// @brief The operation name of an edge source.
/// @param request What describes its filters.
/// @return `edges.<derivative>.<taps>`, and with a crossing search `.<laplacian>.<rows>` behind it.
[[nodiscard]] std::string edge_operation(const EdgeRequest& request);

/// @brief Chooses the backend per image and holds the device path with its results.
class EdgeStage {
 public:
  /// @brief Create a stage with the default policy. It asks for this machine's context with the first image, unless
  /// `policy` gives it one before.
  EdgeStage();

  /// @brief Destroy the stage and its device state.
  ~EdgeStage();

  EdgeStage(const EdgeStage&) = delete;
  EdgeStage& operator=(const EdgeStage&) = delete;

  /// @brief Decide the next images with another policy.
  /// @param policy What the caller asks for.
  /// @param context What the machine offers; its warner and calibration must outlive the stage.
  /// @throws cv::Exception When the download of the last image's results fails; the policy is then unchanged.
  void policy(const BackendPolicy& policy, const BackendContext& context);

  /// @brief The policy.
  /// @return What the caller asked for last.
  [[nodiscard]] const BackendPolicy& policy() const;

  /// @brief Process an image on the device where the policy and the image allow it.
  /// @param img The image.
  /// @param request The settings of the source.
  /// @return True when the device processed the image; false when the caller has to run the CPU source.
  /// @throws std::runtime_error When no context was given and `BackendContext::detect` throws.
  [[nodiscard]] bool process(const cv::Mat& img, const EdgeRequest& request);

  /// @brief The choice of the last `process` and why.
  /// @return The choice; its backend is the CPU before the first call.
  [[nodiscard]] const BackendChoice& choice() const;

  /// @brief Whether the last image's results are the device's.
  /// @return False before the first call.
  [[nodiscard]] bool on_device() const;

  /// @brief The x derivative, downloaded on the first call.
  /// @return A `CV_16S` image.
  [[nodiscard]] const cv::Mat& gx() const;

  /// @brief The y derivative, downloaded on the first call.
  /// @return A `CV_16S` image.
  [[nodiscard]] const cv::Mat& gy() const;

  /// @brief The squared magnitude, downloaded on the first call.
  /// @return A `CV_32S` image.
  [[nodiscard]] const cv::Mat& magnitude() const;

  /// @brief The Laplacian, downloaded on the first call.
  /// @return A `CV_16S` image; empty after a request without a crossing search.
  [[nodiscard]] const cv::Mat& laplace() const;

  /// @brief The largest squared magnitude, found on the device where it still can: that inside the border after a
  /// suppression, and that of the whole image after a search for zero crossings, as the CPU sources give it.
  /// @return The maximum.
  [[nodiscard]] double magnitude_max() const;

  /// @brief Count the squared magnitudes on the device as `ThresholdOtsu` does.
  /// @param lower The magnitude at which the first bin begins.
  /// @param scale The bins per unit of magnitude.
  /// @param single_precision True to compute the bin in `float`, false in `double`.
  /// @param[out] bins The counts, whose size says how many bins there are.
  /// @param[out] tops The largest magnitude of each bin, 0 for an empty one.
  /// @return False when the caller has to count on the CPU: there are too many bins, the scale is not positive and
  /// finite, or the device is gone or failed.
  [[nodiscard]] bool histogram(
      double lower, double scale, bool single_precision, std::vector<std::size_t>& bins, std::vector<int>& tops) const;

  /// @brief Link the last image's edges to their seeds on the device, as `lsfm::hysteresis` does.
  /// @param[out] out The `CV_8S` map.
  /// @return False when the caller has to link on the CPU, because the device is gone or failed.
  [[nodiscard]] bool hysteresis(cv::Mat& out) const;

  /// @brief Link the last image's edges to their seeds on the device, as `lsfm::hysteresis_binary` does.
  /// @param[out] out The `CV_8U` map.
  /// @return False when the caller has to link on the CPU, because the device is gone or failed.
  [[nodiscard]] bool hysteresis_binary(cv::Mat& out) const;

  /// @brief The direction map.
  /// @return A `CV_8S` image.
  [[nodiscard]] const cv::Mat& direction_map() const;

  /// @brief The seeds.
  /// @return Their linear indices in the order the CPU source lists them, which can repeat one after a crossing search.
  [[nodiscard]] const std::vector<std::size_t>& seeds() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
