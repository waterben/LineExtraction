# Since the thesis

What the library does beyond the thesis
([doi:10.15496/publikation-122368](https://doi.org/10.15496/publikation-122368)), and
what gives other results than the release it was submitted with,
[`pre-release-0.1.0-submission-2025-08-05`](https://github.com/waterben/LineExtraction/releases/tag/pre-release-0.1.0-submission-2025-08-05).
Each entry links the pull request that says more.

To repeat a figure of the thesis exactly, use that release.

As in the thesis, a release build uses `-O3` with fast-math, now without giving up NaN and
infinity. A [safe build](BAZEL.md#build-modes) with `-O2` and strict floating point stands
beside it.

With GCC on x86-64 and glibc 2.35 or newer, the release build computes `atan2`, `sin`,
`cos` and `acos` in its loops several values at a time. An angle can differ from the one of
the standard calls in its last digits, and with it a segment here and there of the two
detectors on the Laplacian of phase congruency, `Pclsq` and `Pclsqf`
([finite math](results/finite-math.md)).

## New

The line graph, the coverage score, the test against chance and the color gradient can be
tried in [one notebook](../examples/notebooks/demo_whats_new.ipynb).

- **[The CPU or the GPU](concepts/gpu-backends.md):** gradients, edges, filters,
  descriptors, matching and a line detector run with CUDA where that is faster
  ([73](https://github.com/waterben/LineExtraction/pull/73),
  [102](https://github.com/waterben/LineExtraction/pull/102),
  [118](https://github.com/waterben/LineExtraction/pull/118)).
- **[Line graph](concepts/line-graph.md):** which segments meet and where, and matching
  by the segments around a segment, and by matched points
  ([71](https://github.com/waterben/LineExtraction/pull/71),
  [82](https://github.com/waterben/LineExtraction/pull/82),
  [86](https://github.com/waterben/LineExtraction/pull/86),
  [144](https://github.com/waterben/LineExtraction/pull/144)).
- **[Presets and the coverage score](concepts/detector-presets.md):** tuned settings per
  detector, and scores by the shared length of lines
  ([120](https://github.com/waterben/LineExtraction/pull/120),
  [128](https://github.com/waterben/LineExtraction/pull/128),
  [130](https://github.com/waterben/LineExtraction/pull/130)).
- **[Color gradient](concepts/color-gradients.md):** `ColorSobelDerivative`, `ColorSobelGradient` in Python, finds edges
  between two colors of the same brightness
  ([101](https://github.com/waterben/LineExtraction/pull/101)).
- **Line Analyzer in the browser:** `lsfm_analyzer` shows it in Jupyter and on a page of
  its own, with a guide beside each part, compares detectors, searches their settings
  on marked photos and draws which lines are connected
  ([its README](../python/lsfm_analyzer/README.md),
  [147](https://github.com/waterben/LineExtraction/pull/147),
  [158](https://github.com/waterben/LineExtraction/pull/158),
  [168](https://github.com/waterben/LineExtraction/pull/168)). Its lines and 3D quality
  surface also [work on their own](../python/lsfm_analyzer/README.md#views-on-their-own),
  in a page or a notebook
  ([157](https://github.com/waterben/LineExtraction/pull/157)), and so does the profile
  of a line ([160](https://github.com/waterben/LineExtraction/pull/160)). The line table,
  the detector's settings, the tools and the evaluation against ground truth are parts of
  their own too, with an
  [example web app](../examples/web_app/README.md)
  ([164](https://github.com/waterben/LineExtraction/pull/164)). It shows the
  [direction of the gradient](concepts/direction-display.md) without computing it
  first, takes a notebook's images up to 128 MiB, says why a view cannot draw or
  a page cannot reach the server, and is tested in Chromium, Firefox and WebKit
  ([170](https://github.com/waterben/LineExtraction/pull/170)). The
  [Qt application](../apps/line_analyzer/README.md) stays beside it as a legacy
  application, under its GPL terms.
- **[Significance and joining of lines](concepts/line-joining.md):** how unlikely each
  line is by chance, and a search that joins the pieces of a line
  ([library README](../libs/algorithm/README.md),
  [141](https://github.com/waterben/LineExtraction/pull/141)).
- **[3D lines from several views](concepts/multiview-lines.md):** `MultiviewStereo` builds
  a line from its segments in two or more views with known cameras
  ([36](https://github.com/waterben/LineExtraction/pull/36)).
- **[Stereo reconstruction in Python](concepts/stereo-lines.md):**
  `reconstruct_lines_stereo` and the analyzer's `Pair` match and triangulate the lines
  of a stereo pair, which the [Line Analyzer shows in the
  browser](../python/lsfm_analyzer/README.md#in-the-browser): the matches in the two
  pictures and the 3D lines
  ([36](https://github.com/waterben/LineExtraction/pull/36),
  [121](https://github.com/waterben/LineExtraction/pull/121),
  [159](https://github.com/waterben/LineExtraction/pull/159),
  [165](https://github.com/waterben/LineExtraction/pull/165)).

## Different results

### Edges

- **Zero crossings:** crossings that step over a zero are found, and a response that only
  touches zero is none
  ([88](https://github.com/waterben/LineExtraction/pull/88),
  [105](https://github.com/waterben/LineExtraction/pull/105)).
- **Sobel kernels of 7 taps or more** are scaled, so that strong edges no longer
  saturate. Thresholds mean the same as with 3 and 5 taps
  ([105](https://github.com/waterben/LineExtraction/pull/105)).
- **Phase congruency:** no crash on a first image of 128 x 128 px, and no NaN where both
  sides of the image are odd ([77](https://github.com/waterben/LineExtraction/pull/77)).
- **Quadrature filters and phase congruency as edge sources** keep the thresholds they
  are given. They reset them to 0 on every image
  ([128](https://github.com/waterben/LineExtraction/pull/128)).
- **RCMG,** the color morphological gradient, is written new from its paper. For gray
  images the magnitudes are the same, in color at least 99.7 % of them
  ([124](https://github.com/waterben/LineExtraction/pull/124),
  [measured](results/color-morphological-gradient.md)).
- **Edge linking** crosses a gap straight ahead, where it could turn away
  ([91](https://github.com/waterben/LineExtraction/pull/91)).
- **Edge drawing, linking and patterns** keep a strong pixel on the other side of a turn
  as a new start on both sides. They did so on one side only
  ([200](https://github.com/waterben/LineExtraction/pull/200),
  [measured](results/detector-fixes.md#the-second-strong-neighbor)).
- **Otsu's threshold** is the largest value of the lower class, so compare with
  `value > threshold`. **The least-squares splitters** split at corners; they accepted
  every fit before ([133](https://github.com/waterben/LineExtraction/pull/133)).

### Line detectors

- **`LsdHough` and `LsdLd`** search for edges across a line instead of along it, and find
  more of its length. **`LsdLdES`** had the same defect, and did not
  compile with the Hough transform ([83](https://github.com/waterben/LineExtraction/pull/83),
  [89](https://github.com/waterben/LineExtraction/pull/89),
  [measured](results/detector-fixes.md)). `LsdHoughP` no longer loses
  parts of edges ([83](https://github.com/waterben/LineExtraction/pull/83)).
- **`LsdEL` with its test against chance** keeps more lines: at a break, it dropped the
  part in front ([133](https://github.com/waterben/LineExtraction/pull/133),
  [measured](results/detector-fixes.md)).
- **`LsdFBW`** uses an angle tolerance that is set after its construction
  ([135](https://github.com/waterben/LineExtraction/pull/135)).
- **`LsdEP`** returns every line with its bright side on the same side as the other
  detectors. The parts of an edge cut at a corner could run the other way
  ([105](https://github.com/waterben/LineExtraction/pull/105)).
- **`LsdCP` with an `edge_max_gap` above 0** stops at the border of the image. It read
  beyond its edge map and could crash.
- **`LsdCC` and `LsdCP`** give the points each line was fitted to
  ([86](https://github.com/waterben/LineExtraction/pull/86)).
- **Settings a detector cannot work with** are refused with an error instead of a crash
  ([135](https://github.com/waterben/LineExtraction/pull/135)).

### Lines and matching

- **Line optimizer:** dlib is replaced by LBFGS++, or by cppoptlib in a build with that
  flag. The stop rule is relative to the value that is optimized
  ([53](https://github.com/waterben/LineExtraction/pull/53)).
- **Pairwise line matcher and rotation filter** are written new from their papers. They
  need no ARPACK, keep more right matches and are faster
  ([117](https://github.com/waterben/LineExtraction/pull/117),
  [127](https://github.com/waterben/LineExtraction/pull/127)). The rotation filter keeps
  every rotation that fits about as well, and rejects the pairs that fit none
  ([200](https://github.com/waterben/LineExtraction/pull/200),
  [measured](results/line-matching.md#rotation-filter)).
- **LBD** gives a descriptor of zeros for a segment shorter than one pixel and for one
  without any gradient around it. It gave values that are no numbers
  ([200](https://github.com/waterben/LineExtraction/pull/200)).
- **Stereo and motion matchers:** the distance thresholds, which were ignored, apply,
  and angles around 0 degrees match
  ([104](https://github.com/waterben/LineExtraction/pull/104)).
- **`RotateOperator`** turns its image. It left the image as it was, also in the
  release ([tables of the thesis](results/thesis-tables.md)).
- **`LineConnect`** joins only segments that lie on one line, and the new segment spans
  their farthest end points. It joined any two with close ends, at a corner too
  ([line joining](results/line-joining.md)).
- **`FdcGenericLR`** has an offset `pos` of 2 by default. With -1 both of its halves read
  the same rows ([descriptors](results/line-descriptors.md#left-right-and-generic-descriptors)).
- **Interpolation outside the image** takes the value of the border instead of
  extrapolating. Rounding to the nearest pixel, which LBD uses, always did
  ([104](https://github.com/waterben/LineExtraction/pull/104)).
- **`reconstruct_lines_stereo`** takes a match's left line from the match. After the
  first line without a candidate, every match named another one
  ([159](https://github.com/waterben/LineExtraction/pull/159)). It keeps a match only if
  each of its lines is the other's closest candidate
  ([200](https://github.com/waterben/LineExtraction/pull/200),
  [measured](results/reconstruction-benchmark.md#the-cross-check)).
- **`reconstruct_lines_stereo(neighbor_check=True)`** drops a 3D line whose depth none
  of the neighbors of its segment in the left image shares. It is off by default
  ([measured](results/reconstruction-benchmark.md#the-neighbor-check)).
- **`StereoPlane`** gives segments for level image lines. It refused them also where the
  cameras are one above the other, and their depth is seen
  ([159](https://github.com/waterben/LineExtraction/pull/159)).
