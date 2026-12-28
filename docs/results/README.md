# Results

One report per question, with the data, the machine and the commands that repeat it.

<!-- overview: written by tools/quality/docs_pages.py -->

| Report | Question | Answer | Measured |
| --- | --- | --- | --- |
| [Detector Scores](detector-scores.md) | How well does each line detector find the lines of photos, with its defaults and with the shipped presets? | With the "balanced" preset LsdFGioi, LsdCC and LsdFBW lead with an F1 of 0.68 to 0.70 at about 370 lines per photo. Every detector gains over its defaults. | 2026-12-26 |
| [LBD Descriptor Benchmark](line-descriptors.md) | Does the library's LBD descriptor match lines better than the one of OpenCV, and with which bands? | 79 % of its 30 best matches are right against 68 % with OpenCV's binary LBD, at 1.2 times the run time. In a sweep over 30 of the pairs, 11 bands of 7 px did best, 2 points above the default of 9. | 2026-03-04 |
| [Line Graph Report](line-graph.md) | Does the line graph find the junctions of a photo, and does it help to match lines between two views? | It finds about half of the annotated junctions. Matching by it raises the average precision over LBD alone from 0.37 to 0.63 on flat scenes and from 0.25 to 0.48 on scenes with depth, and there to 0.63 with matched points. | 2026-12-28 |

<!-- /overview -->

The run times of the C++ code are measured by the programs in
[`evaluation/performance`](../../evaluation/performance/README.md), and those of the
thesis by the programs in [`evaluation/thesis`](../../evaluation/thesis/README.md).

To add a report, copy [`template.md`](template.md), name it in the `reports` of its
concept, then run `python3 -m tools.ci.targets run docs-pages`.
