# Concepts

One page per idea: what it does, how it works, where it ends, and what was measured.
The thesis is cited at the [start page](../README.md).

<!-- overview: written by tools/quality/docs_pages.py -->

| Concept | Idea | Against the thesis | Results |
| --- | --- | --- | --- |
| [3D lines from several views](multiview-lines.md) | Builds a 3D line from its segments in two or more views with known cameras. | New | [Multiview Line Triangulation Report](../results/multiview-lines.md) |
| [Color gradients](color-gradients.md) | Edges from all color channels, also between two colors of the same brightness. | Changed | [Color Gradient Report](../results/color-gradient.md)<br>[Color Morphological Gradient Report](../results/color-morphological-gradient.md)<br>[Tables of the Thesis](../results/thesis-tables.md)<br>**Not measured yet:** The color morphological gradient is scored against marked lines only as a variant of LsdEL. |
| [Detector presets and the coverage score](detector-presets.md) | Tuned settings per detector, found by a search that scores the shared length of detected and marked lines, and four sliders that move from there. | New | [Detector Scores](../results/detector-scores.md)<br>[Detector Comparison and Parameter Search Report](../results/parameter-search.md) |
| [Edge detection and zero crossings](edge-detection.md) | From a gradient or a Laplacian to edge pixels, by thinning and thresholds. | Changed | [Edge Pixel Report](../results/edge-pixels.md)<br>[Loops That Need Finite Math](../results/finite-math.md)<br>[Header Defects Report](../results/header-defects.md)<br>[Run Times Against the Thesis](../results/thesis-runtime.md)<br>[Tables of the Thesis](../results/thesis-tables.md)<br>**Not measured yet:** No scores of the edge pixels against marked edges. |
| [Gradient direction for display](direction-display.md) | The gradient direction as an 8 bit image, without computing the direction first. | New | [Direction Display Report](../results/direction-display.md) |
| [Joining lines and the NFA filter](line-joining.md) | Joins the pieces of a broken line, and tells by its NFA how unlikely a line is by chance. | New | [Line Joining and NFA Filter Report](../results/line-joining.md) |
| [Line descriptors](line-descriptors.md) | A row of numbers per segment, from the gradients in bands beside it, that is similar for the same line in two images. | Changed | [LBD Descriptor Benchmark](../results/line-descriptors.md) |
| [Line detectors](line-detectors.md) | Nine detectors with presets, and four more, turn the edges of an image into line segments, by linking edge pixels, by growing regions or by voting. | Changed | [Detector Scores](../results/detector-scores.md)<br>[Detector Fixes Report](../results/detector-fixes.md)<br>[Run Times Against the Thesis](../results/thesis-runtime.md) |
| [Line graph](line-graph.md) | A graph of which segments meet, where and how certainly, and matching between two views that uses the segments around each segment. | New | [Line Graph Report](../results/line-graph.md) |
| [Line matching](line-matching.md) | Which segment of a second image is the same line, from descriptors, geometry and how lines lie to each other. | Changed | [Line Matching Report](../results/line-matching.md)<br>**Not measured yet:** The point matchers have tests, but no scores on photos. |
| [Line refinement](line-refinement.md) | Moves a detected segment sideways and turns it until it follows the strongest gradient. | Changed | [Line Optimizer Report](../results/line-optimizer.md)<br>[Line Refinement Report](../results/line-refinement.md) |
| [Matching lines of two pictures and 3D lines](stereo-lines.md) | Match the lines of two pictures, and cut the planes through each camera and its image line to get 3D lines. | Changed | [Stereo Line Matching and 3D Lines Report](../results/stereo-lines.md)<br>[3D Line Reconstruction Benchmark](../results/reconstruction-benchmark.md)<br>**Not measured yet:** Pairs that are not rectified have tests with known lines, but no scores on photos. |
| [The CPU or the GPU](gpu-backends.md) | Runs a stage of line extraction on the CPU or on a CUDA device, whichever is faster for the input. | New | [GPU Speed and Thresholds](../results/gpu-speed.md)<br>[Images on the Device and Streams](../results/gpu-device-input.md)<br>[Results that Stay on the Device](../results/gpu-device-lines.md) |

<!-- /overview -->

Algorithms that are not listed have no page yet. The `README.md` of their library in
[`libs/`](../../libs/) says how to use them.

To add one, copy [`template.md`](template.md), then run
`python3 -m tools.ci.targets run docs-pages`.
