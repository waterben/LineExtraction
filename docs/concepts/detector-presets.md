---
summary: Tuned settings per detector, found by a search that scores the shared length of detected and marked lines, and four sliders that move from there.
code:
  - resources/presets/lsd_presets.json
  - libs/algorithm/include/algorithm/detector_profile.hpp
  - libs/algorithm/include/algorithm/image_analyzer.hpp
  - libs/algorithm/include/algorithm/accuracy_measure.hpp
  - libs/algorithm/include/algorithm/param_search.hpp
  - evaluation/python/tools/optimize_presets.py
  - python/lsfm_analyzer/parameter_search.py
thesis: new
reports:
  - detector-scores
  - parameter-search
---
# Detector presets and the coverage score

## Idea

Every detector has its own thresholds, with names and units of its own. A user wants to
say "fewer, safer lines" or "find everything" instead. So a search tries hundreds of
settings on photos with marked lines and keeps three per detector, and a profile of four
sliders moves between them.

## How it works

**The score.** `CoverageMeasure` compares lengths. A detected and a marked line share the
part where they lie within 2 px of each other and differ by at most 10 degrees. Precision
is the shared part of what was detected, recall the shared part of what was marked, and
F1 joins both. A line found in two pieces counts for what the pieces cover. Matching
whole segments instead, as `AccuracyMeasure` does, would count it as one miss and two
errors.

**The search.** `optimize_presets.py` draws 500 random settings per detector, tries 501
more near the best ones, and picks:

- **balanced:** the best F1 with at most 400 lines per photo,
- **fast:** the best precision that keeps half of the recall of "balanced", with at most
  400 lines,
- **accurate:** the best recall that keeps three quarters of the precision of "balanced",
  with any number of lines.

**A search of your own.** `search_parameters` of the
[web Line Analyzer](../../python/lsfm_analyzer/README.md#parameter-search) runs the same
kind of search on your photos with marked lines, and reports the best settings.

**The profile.** `DetectorProfile` starts from "balanced" with its sliders for detail, gap
tolerance, minimal length and precision at 50. `DetectorProfile::from_image` measures
contrast, noise, edge density and dynamic range first, and moves away from the preset
only for an unusual image.

The sliders and the calls are described in the
[library's README](../../libs/algorithm/README.md#detectorprofile).

## Limits

- The score needs photos in which every line is marked. Where only the main lines are
  marked, right detections count as wrong, and the search picks settings that find too
  little.
- The number of lines has to be looked at too, since a line found twice is not
  punished.
- The presets were searched on photos of streets of 640 x 480 px. They carry over to
  the photos of rooms in Wireframe. Other kinds of images were not measured.
- Adapting to the image changes the scores hardly at all on these photos.

## Since the thesis

All of it is new. The thesis has neither tuned settings nor scores against marked lines.

## Sources

- York Urban: P. Denis, J. H. Elder, F. J. Estrada, "Efficient Edge-Based Methods for
  Estimating Manhattan Frames in Urban Imagery", ECCV 2008.
- Every line marked in it: N.-G. Cho, A. Yuille, S.-W. Lee, "A Novel Linelet-Based
  Representation for Line Segment Detection", IEEE TPAMI 40(5), 2018.
