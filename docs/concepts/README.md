# Concepts

One page per idea: what it does, how it works, where it ends, and what was measured.
The thesis is cited at the [start page](../README.md).

<!-- overview: written by tools/quality/docs_pages.py -->

| Concept | Idea | Against the thesis | Results |
| --- | --- | --- | --- |
| [Detector presets and the coverage score](detector-presets.md) | Tuned settings per detector, found by a search that scores the shared length of detected and marked lines, and four sliders that move from there. | New | [Detector Scores](../results/detector-scores.md)<br>[Detector Comparison and Parameter Search Report](../results/parameter-search.md) |
| [Gradient direction for display](direction-display.md) | The gradient direction as an 8 bit image, without computing the direction first. | New | [Direction Display Report](../results/direction-display.md) |
| [Line descriptors](line-descriptors.md) | A row of numbers per segment, from the gradients in bands beside it, that is similar for the same line in two images. | Changed | [LBD Descriptor Benchmark](../results/line-descriptors.md)<br>**Not measured yet:** The left-right and the generic descriptors have tests, but no scores on photos. |
| [Line detectors](line-detectors.md) | Nine detectors with presets, and four more, turn the edges of an image into line segments, by linking edge pixels, by growing regions or by voting. | Changed | [Detector Scores](../results/detector-scores.md) |
| [Line graph](line-graph.md) | A graph of which segments meet, where and how certainly, and matching between two views that uses the segments around each segment. | New | [Line Graph Report](../results/line-graph.md) |
| [Matching lines of two pictures and 3D lines](stereo-lines.md) | Match the lines of two pictures, and cut the planes through each camera and its image line to get 3D lines. | Changed | [Stereo Line Matching and 3D Lines Report](../results/stereo-lines.md)<br>**Not measured yet:** Pairs that are not rectified have tests with known lines, but no scores on photos. |

<!-- /overview -->

Algorithms that are not listed have no page yet. The `README.md` of their library in
[`libs/`](../../libs/) says how to use them.

To add one, copy [`template.md`](template.md), then run
`python3 -m tools.ci.targets run docs-pages`.
