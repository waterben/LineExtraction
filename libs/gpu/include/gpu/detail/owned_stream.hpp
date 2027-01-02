//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file owned_stream.hpp
/// @brief A CUDA stream a class makes for its own work.

#pragma once

#include <gpu/device_view.hpp>

#include <memory>

namespace lsfm {
namespace detail {

/// @brief A stream that neither waits for the default stream nor holds it up, freed with the object.
class OwnedDeviceStream {
 public:
  /// @brief Make a stream on a device.
  /// @param device The CUDA device index.
  /// @throws cv::Exception When the device fails. A build without CUDA makes the default stream.
  explicit OwnedDeviceStream(int device);

  /// @brief Free the stream; the work on it still finishes.
  ~OwnedDeviceStream();

  /// @brief The object owns a stream, so it is not copyable.
  OwnedDeviceStream(const OwnedDeviceStream&) = delete;

  /// @brief The object is not assignable, for the reason it is not copyable.
  /// @return The object assigned to; the function is deleted.
  OwnedDeviceStream& operator=(const OwnedDeviceStream&) = delete;

  /// @brief The stream.
  /// @return A view of it, which the object must outlive.
  [[nodiscard]] DeviceStream stream() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace detail
}  // namespace lsfm
