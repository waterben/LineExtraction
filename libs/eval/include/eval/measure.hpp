//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file measure.hpp
/// @brief Evaluation measure interfaces and helpers.

#pragma once

#include <any>
#include <map>
#include <string>
#include <vector>

namespace lsfm {

/// @brief Component-based metadata container
///
/// Uses std::any for type-erased storage of arbitrary metadata.
/// This allows flexible extension without modifying the base class.
using MetadataMap = std::map<std::string, std::any>;

/// @brief Base measure class with component-based metadata
///
/// Design principles:
/// - Generic base without domain-specific fields (no width/height here)
/// - Component-based metadata for flexible extension
/// - Easy to serialize/deserialize
/// - Python-binding friendly through simple types
struct Measure {
  virtual ~Measure() = default;

  /// @brief Name of source (image/file/dataset)
  std::string source_name{};

  /// @brief Name of task that produced this measure
  std::string task_name{};

  /// @brief Component-based metadata container
  /// Use this to add domain-specific data:
  /// - CV: "width", "height" as double
  /// - Network: "host", "port"
  /// - Custom: any key-value pairs
  MetadataMap metadata{};

  /// @brief Clear all data
  virtual void clear() { metadata.clear(); }

  /// @brief Get metadata value with type
  ///
  /// @tparam T Type the value was stored with; it has to match exactly, no conversion is done
  /// @param key Metadata key
  /// @param default_value Value returned if there is no entry of type T under @p key
  /// @return A copy of the stored value, or @p default_value
  template <typename T>
  T get_metadata(const std::string& key, const T& default_value = T{}) const {
    auto it = metadata.find(key);
    if (it != metadata.end()) {
      try {
        return std::any_cast<T>(it->second);
      } catch (const std::bad_any_cast&) {
        return default_value;
      }
    }
    return default_value;
  }

  /// @brief Set metadata value
  ///
  /// An existing value under the key is replaced.
  /// @tparam T Type of the stored value
  /// @param key Metadata key
  /// @param value Value to copy into the metadata
  template <typename T>
  void set_metadata(const std::string& key, const T& value) {
    metadata[key] = value;
  }

  /// @brief Check if metadata key exists
  ///
  /// @param key Metadata key
  /// @return True if a value of any type is stored under @p key
  bool has_metadata(const std::string& key) const { return metadata.find(key) != metadata.end(); }
};

/// @brief Container for multiple measures
using MeasureVector = std::vector<Measure>;

/// @brief Map of measures by source name
using MeasuresMap = std::map<std::string, Measure>;

}  // namespace lsfm
