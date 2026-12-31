//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************

#include <algorithm/detector_profile.hpp>
#include <algorithm/preset_store.hpp>
#include <eval/runfiles.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <set>
#include <string>

using namespace lsfm;

namespace {

std::set<std::string> parameterNames(const PresetStore& store, const std::string& detector, const std::string& preset) {
  std::set<std::string> names;
  for (const auto& param : store.get(detector, preset)) names.insert(param.name);
  return names;
}

PresetStore shippedPresets() {
  return PresetStore(Runfiles::CreateForTest()->Rlocation("_main/resources/presets/lsd_presets.json"));
}

}  // namespace

// A preset only sets the parameters it names, on a detector that may still hold
// those of the preset chosen before. With the same names in all presets of a
// detector, the result does not depend on the order in which they are chosen.
TEST(LsdPresetsTest, PresetsOfADetectorSetTheSameParameters) {
  const PresetStore store = shippedPresets();
  // 9 detectors, and the 15 variants of LsdEL in the line analyzer.
  ASSERT_EQ(store.detector_names().size(), 24u);
  for (const auto& detector : store.detector_names()) {
    SCOPED_TRACE(detector);
    const auto balanced = parameterNames(store, detector, PresetStore::BALANCED);
    EXPECT_FALSE(balanced.empty());
    EXPECT_EQ(parameterNames(store, detector, PresetStore::FAST), balanced);
    EXPECT_EQ(parameterNames(store, detector, PresetStore::ACCURATE), balanced);
  }
}

// The profile holds a copy of the balanced presets, which must follow a new search.
TEST(LsdPresetsTest, ProfileWithAllKnobsInTheMiddleIsTheBalancedPreset) {
  const PresetStore store = shippedPresets();
  const DetectorProfile neutral(50, 50, 50, 50);
  for (const auto& detector : DetectorProfile::supported_detectors()) {
    SCOPED_TRACE(detector);
    const auto profile = neutral.to_params(detector);
    for (const auto& wanted : store.get(detector, PresetStore::BALANCED)) {
      const auto it =
          std::find_if(profile.begin(), profile.end(), [&](const auto& p) { return p.name == wanted.name; });
      ASSERT_NE(it, profile.end()) << wanted.name;
      EXPECT_NEAR(static_cast<double>(it->value), static_cast<double>(wanted.value), 1e-9) << wanted.name;
    }
  }
}
