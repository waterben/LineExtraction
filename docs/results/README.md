# Results

One report per question, with the data, the machine and the commands that repeat it.

<!-- overview: written by tools/quality/docs_pages.py -->

| Report | Question | Answer | Measured |
| --- | --- | --- | --- |
| [3D Line Reconstruction Benchmark](reconstruction-benchmark.md) | How many 3D lines does the stereo reconstruction build, and how right is their depth? | On ten Middlebury scenes it keeps 4,747 lines, and 81 % of those whose true depth is known lie within 5 % of it. Before a fix of the pairing of the matches it kept 436, of which 19 % did. | 2026-12-29 |
| [Color Gradient Report](color-gradient.md) | What does reading all color channels gain over the gray image? | Almost nothing on photos. With ColorSobelDerivative the F1 of four detectors rises by at most 0.004 on York Urban and at most 0.003 on Wireframe, and detection takes about 4 times as long. | 2026-12-28 |
| [Color Morphological Gradient Report](color-morphological-gradient.md) | What did writing the color morphological gradient new from its paper change? | With rejected pairs it is up to 10 times as fast. Without rejection its magnitudes equal the old ones at every pixel tested, with rejection at 99.9 % of them or more. | 2026-12-28 |
| [Detector Comparison and Parameter Search Report](parameter-search.md) | What does a parameter search gain over a detector's "balanced" preset, and how many parameter sets does it need? | Its F1 is 0.03 to 0.08 higher when the number of lines does not matter, and not higher with at most 400 lines per photo. For six of seven detectors 200 sets come within 0.01 of the score of 500. | 2026-12-28 |
| [Detector Scores](detector-scores.md) | How well does each line detector find the lines of photos, with its defaults and with the shipped presets? | With the "balanced" preset LsdFGioi, LsdCC and LsdFBW lead with an F1 of 0.68 to 0.70 at about 370 lines per photo. Every detector gains over its defaults. | 2026-12-28 |
| [Direction Display Report](direction-display.md) | What does the direction layer add to a detection in the Line Analyzer, before and with the display path that skips the float direction? | It adds 10 to 14 % to LsdEL and LsdEP at 2 megapixels, on 4 cores and on 1, down from about 100 %. That is within the target of a fifth. | 2026-12-29 |
| [Edge Pixel Report](edge-pixels.md) | What did the fixes of the zero crossings and of large Sobel kernels change in the edges found? | On office.png the Laplacian finds 0.5 % fewer edge pixels, since a response that only touches zero is no crossing any more. A Sobel of 7 or 11 taps finds 39 % and 36 % fewer, because its response no longer saturates. | 2026-12-28 |
| [LBD Descriptor Benchmark](line-descriptors.md) | Does the library's LBD descriptor match lines better than the one of OpenCV, and with which bands? | 79 % of its 30 best matches are right against 68 % with OpenCV's binary LBD, at 1.05 times the run time. 11 bands did 2 points better than 9 in a sweep over 30 pairs, and no better on 245 other pairs. The left-right and the generic descriptors find less than half as many lines as LBD. | 2026-12-28 |
| [Line Graph Report](line-graph.md) | Does the line graph find the junctions of a photo, and does it help to match lines between two views? | It finds about half of the annotated junctions. Matching by it raises the average precision over LBD alone from 0.37 to 0.63 on flat scenes and from 0.25 to 0.48 on scenes with depth, and there to 0.63 with matched points. | 2026-12-29 |
| [Line Joining and NFA Filter Report](line-joining.md) | Does joining detected lines, or filtering them by their NFA, improve them on photos? | With its defaults, LineContinuityOptimizer gives 16 to 31 % fewer lines on York Urban and lowers the F1 by 0.02 to 0.03. The contrast NFA filter raises the F1 of the "accurate" preset by 0.02 to 0.04 with about half the lines. | 2026-12-29 |
| [Line Matching Report](line-matching.md) | How many line matches between two views are right, and what did the rewrites of the matchers change? | The pairwise matcher is now 4 to 8 times as fast as before the rewrites and finds lines again in rotated views, where it found 7 % to 13 % at 45° and 90°. The rewritten rotation filter rejects fewer wrong pairs than the old one. | 2026-12-28 |
| [Line Optimizer Report](line-optimizer.md) | Which solver refines a line best, and how fast is it without dlib? | LBFGS++, the default, takes 140 µs per line and ends 0.001 px from the true line, as cppoptlib's BFGS and L-BFGS-B do. Its conjugate gradient is 9 times slower. | 2026-12-28 |
| [Line Refinement Report](line-refinement.md) | How much does PrecisionOptimize gain on the lines a detector finds? | On pictures with known edges and no noise it lowers the median distance of a detected line from its edge from 0.14 to 0.18 px to below 0.04 px, and below 0.02 px with bicubic in place of bilinear interpolation. With noise of 20 gray values it lowers it by a quarter to a third. | 2026-12-29 |
| [Multiview Line Triangulation Report](multiview-lines.md) | How accurate are the 3D lines MultiviewStereo makes from several views? | With 0.5 px of noise on the end points, the median line lies 0.16 % of the camera distance off its true line with two views 60° apart, and 0.10 % with nine views across the same angle. The angle between the views matters more than their number. | 2026-12-29 |
| [Run Times Against the Thesis](thesis-runtime.md) | How long do the algorithms of the thesis take today, on the thesis' ZBook, and why are some slower? | Most methods take about as long as then or less. The splits and the NFA tests take longer, because two fixes make them do work they skipped. The line fits, the splits and the CUDA FFT looked slower than they are, because this measurement was built without the -O3 -ffast-math of the thesis, and its benchmarks also timed memory allocation. Release builds use these flags again. | 2026-12-30 |
| [Stereo Line Matching and 3D Lines Report](stereo-lines.md) | How well are the lines of a rectified pair matched, and how accurate are the 3D lines made of the matches? | The stereo matcher gets 91 % of its matches right and finds 77 % of the findable lines, with a median depth error of 0.60 %. The defaults were chosen on the same scenes. | 2026-12-29 |
| [Tables of the Thesis](thesis-tables.md) | Do the programs of the thesis still give its tables of errors and precision? | The sub-pixel, gradient orientation, phase and denoising tables come out as in the thesis but for a few values. The information gain of color over gray edges is 0.3 to 2.1 points lower. | 2026-12-29 |

<!-- /overview -->

The run times of the C++ code are measured by the programs in
[`evaluation/performance`](../../evaluation/performance/README.md), and those of the
thesis by the programs in [`evaluation/thesis`](../../evaluation/thesis/README.md).
The measurements of the GPU code are on the
[`cuda` branch](https://github.com/waterben/LineExtraction/blob/cuda/evaluation/performance/README.md#measured-results).

To add a report, copy [`template.md`](template.md), name it in the `reports` of its
concept, then run `python3 -m tools.ci.targets run docs-pages`.
