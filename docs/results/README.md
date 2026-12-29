# Results

One report per question, with the data, the machine and the commands that repeat it.

<!-- overview: written by tools/quality/docs_pages.py -->

| Report | Question | Answer | Measured |
| --- | --- | --- | --- |
| [Detector Comparison and Parameter Search Report](parameter-search.md) | What does a parameter search gain over a detector's "balanced" preset, and how many parameter sets does it need? | Its F1 is 0.03 to 0.08 higher when the number of lines does not matter, and not higher with at most 400 lines per photo. For six of seven detectors 200 sets come within 0.01 of the score of 500. | 2026-12-28 |
| [Detector Scores](detector-scores.md) | How well does each line detector find the lines of photos, with its defaults and with the shipped presets? | With the "balanced" preset LsdFGioi, LsdCC and LsdFBW lead with an F1 of 0.68 to 0.70 at about 370 lines per photo. Every detector gains over its defaults. | 2026-12-26 |
| [Direction Display Report](direction-display.md) | What does the direction layer add to a detection in the Line Analyzer, before and with the display path that skips the float direction? | On 4 cores it adds 11 to 12 % to LsdEL and LsdEP at 2 megapixels, down from about 100 %, the same as the magnitude layer. On 1 core it adds about a third. | 2026-12-28 |
| [LBD Descriptor Benchmark](line-descriptors.md) | Does the library's LBD descriptor match lines better than the one of OpenCV, and with which bands? | 79 % of its 30 best matches are right against 68 % with OpenCV's binary LBD, at 1.2 times the run time. In a sweep over 30 of the pairs, 11 bands of 7 px did best, 2 points above the default of 9. | 2026-03-04 |
| [Line Graph Report](line-graph.md) | Does the line graph find the junctions of a photo, and does it help to match lines between two views? | It finds about half of the annotated junctions. Matching by it raises the average precision over LBD alone from 0.37 to 0.63 on flat scenes and from 0.25 to 0.48 on scenes with depth, and there to 0.63 with matched points. | 2026-12-28 |
| [Stereo Line Matching and 3D Lines Report](stereo-lines.md) | How well are the lines of a rectified pair matched, and how accurate are the 3D lines made of the matches? | The stereo matcher gets 91 % of its matches right and finds 77 % of the findable lines, with a median depth error of 0.60 %. The defaults were chosen on the same scenes. | 2026-12-28 |

<!-- /overview -->

The run times of the C++ code are measured by the programs in
[`evaluation/performance`](../../evaluation/performance/README.md), and those of the
thesis by the programs in [`evaluation/thesis`](../../evaluation/thesis/README.md).

To add a report, copy [`template.md`](template.md), name it in the `reports` of its
concept, then run `python3 -m tools.ci.targets run docs-pages`.
