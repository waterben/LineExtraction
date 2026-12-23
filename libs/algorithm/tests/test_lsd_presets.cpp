//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************

#include <algorithm/preset_store.hpp>
#include <eval/runfiles.hpp>

#include <gtest/gtest.h>

#include <set>
#include <string>

using namespace lsfm;

namespace {

std::set<std::string> parameterNames(const PresetStore& store, const std::string& detector, const std::string& preset) {
  std::set<std::string> names;
  for (const auto& param : store.get(detector, preset)) names.insert(param.name);
  return names;
}

}  // namespace

// A preset only sets the parameters it names, on a detector that may still hold
// those of the preset chosen before. With the same names in all presets of a
// detector, the result does not depend on the order in which they are chosen.
TEST(LsdPresetsTest, PresetsOfADetectorSetTheSameParameters) {
  const PresetStore store(Runfiles::CreateForTest()->Rlocation("_main/resources/presets/lsd_presets.json"));
  ASSERT_EQ(store.detector_names().size(), 9u);
  for (const auto& detector : store.detector_names()) {
    SCOPED_TRACE(detector);
    const auto balanced = parameterNames(store, detector, PresetStore::BALANCED);
    EXPECT_FALSE(balanced.empty());
    EXPECT_EQ(parameterNames(store, detector, PresetStore::FAST), balanced);
    EXPECT_EQ(parameterNames(store, detector, PresetStore::ACCURATE), balanced);
  }
}
