# lsfm_analyzer

The state of one Line Analyzer session -- image, preprocessing, detector,
parameters, presets, lines, layers, tools and ground truth -- and a request
interface that any front end can build on. It needs `numpy`, `Pillow` and the `lsfm` bindings alone: no
web framework, no GUI and no contrib module. The web server,
`lsfm_analyzer.server`, needs `tornado` besides, and the notebook widget,
`lsfm_analyzer.widget`, needs `anywidget`.

One front end detects, tunes, inspects and changes lines, and there are three
ways to use it:

- the [web server](#web-server), which serves [the page](#the-page) to a browser
  on the same machine;
- the [notebook widget](#notebook-widget), in a cell's output, on a session in
  the kernel;
- the [HTML element](#html-element), in another application's page, on a running
  server.

Single parts of the front end can also be used
[on their own](#views-on-their-own), in a page or a notebook: the views of the
lines, the quality surface and the profile, and the panels for the line table,
the detector's settings, the tools and the evaluation.

A script uses the [session](#usage) directly, and can let the page or a
notebook follow it: the [live view](#live-view-of-a-script).

## Install

The package is the wheel `lsfm-analyzer`, MIT licensed. It requires the `lsfm`
wheel of the same version, which holds the bindings, and like it needs CPython
3.12 on Linux. A release has both files; its `lsfm` wheel needs glibc 2.38 or
newer, as Ubuntu 24.04 has. From a checkout:

```bash
bazel build --config=release //python:lsfm_wheel //python:lsfm_analyzer_wheel
pip install bazel-bin/python/lsfm-*.whl bazel-bin/python/lsfm_analyzer-*.whl
lsfm-analyzer   # starts the web server and opens its page
```

The installed package has the parameter presets and the two
[examples](#examples) with ground truth inside; JupyterLab for the widget is not
among its requirements.

## Usage

What a session does with its image, detector and lines is specified in
[the analyzer core spec](../../openspec/specs/analyzer-core/spec.md).

Under Bazel, depend on `//python/lsfm_analyzer`. In a checkout without an
installed wheel, build the bindings once and put `python/` on the path:

```bash
python3 -m tools.ci.targets run bindings-env
PYTHONPATH=python uv run python
```

A script uses the session directly:

```python
from pathlib import Path

from lsfm_analyzer import Session

session = Session("LsdCC")
session.load_image(Path("resources/windmill.jpg").read_bytes())
session.apply_preset("balanced")
session.set_parameters({"edge_min_pixels": 20})
lines = session.detect()  # (n, 6): x1, y1, x2, y2, normal_x, normal_y
shown = session.layer_image("mag")  # 8 bit, shown.lowest to shown.highest
value = session.layer_value("mag", 10, 20)  # the exact value at x, y
mean, deviation = session.profile(0, [-2, 0, 2], layer="mag")
session.reset_parameters()  # back to a new detector's values
```

A scaled image is resampled as `interpolation` says: `linear`, the default,
`nearest`, `cubic`, `area` or `lanczos`, set by
`session.set_preprocessing(scale=2.0, interpolation="cubic")`.

### Examples

`session.load_example(name)` loads one of the example images,
`lsfm_analyzer.examples.available()` lists them: `easy` and `hard`, two synthetic
images that come with the ground truth of their lines, and in a checkout the
photos and drawings of [`resources`](../../resources/README.md): `windmill`,
`office`, `circle` and `step line`. Without ground truth of its own, the ground
truth there is stays.

The lines of a detection can be changed:

```python
move = {"shift": 1.5, "rotate": 2.0, "start": -3.0, "end": 3.0}
moved = session.moved_line(0, **move)  # where line 0 would go, (6,)
mean, deviation = session.profile(0, [-2, 0, 2], move=move)  # and its profile
session.move_line(0, **move)  # keep it
session.set_line(1, 10.0, 10.0, 90.0, 12.0)  # from the first to the second point
session.steps  # ["Move line 0", "Set line 1"]
session.undo()  # takes back the last step
Path("repeat.py").write_text(session.script())
```

The quality of a line, the mean linear Sobel magnitude of the prepared image
along it, can be sampled around it:

```python
surface = session.quality_surface(0, shift=2.0, rotation=1.0, samples=41)
surface.values  # float64, one row per rotation and one column per shift
surface.value  # at the line as it is, the middle of the grid
surface.best_shift, surface.best_rotation, surface.best_value  # the optimizer's
```

Shift and rotation mean what they do for a move, and `move=` samples around
where a move would put the line. `shift` is above 0 and at most 20 pixels,
`rotation` above 0 and at most 45 degrees, `samples` an odd number from 3 to
101, and `interpolation` one of `nearest`, `nearest_round`, `bilinear` (the
default) and `bicubic`. `layer` takes the values of a detector's layer, such as
`mag`, in place of the linear Sobel magnitude. Along a line, one sample is read
every `step` pixels, 1 by default, or `points` samples from end to end, and
`fast` samples at whole pixels. The best position is the one `Optimize position`
with the same values and its default stop settings would move the line to; a
value of the grid can be higher. No line changes.

The gradient of the prepared image can be had as arrows, without a detection:

```python
arrows = session.gradient_arrows(cell=4, threshold=10, scaled=True)
arrows  # float32, (n, 4): x1, y1, x2, y2 in pixels
```

The image is cut into blocks of `cell` x `cell` pixels, `cell` from 1 (the
default) to 100. A block whose mean Sobel magnitude is above `threshold` (10) has
one arrow along its mean gradient, from the darker to the brighter side,
centered on the block and at most as long as the block is wide. With
`scaled=False` every arrow is that long.

A detector with a quadrature filter, the `LsdEL` variants with `QFSt`, `SQ`,
`SQF`, `SQLGF` or a phase congruency (`PC...`), gives the responses as layers
too, `even`, `odd`, `energy` and `phase`, and their phase can be drawn as arrows:

```python
session.set_detector("LsdEL QFSt Odd")
session.detect()
arrows = session.phase_arrows(cell=8, threshold=10, direction=False)
```

A block's arrow is at the mean phase of its pixels, each weighted by its energy,
as [`le_imgproc.angle_arrows`](../../libs/imgproc/python/README.md#gradient-arrows)
makes them. It is kept if the block's mean energy is above `threshold`, in the
filter's own units, so a value that suits one filter can be high or low for
another. A step edge has the phase 0 and points right, a line has the phase
pi / 2 or -pi / 2 and points down or up; `direction=True` turns each arrow by
the gradient direction, so that a step edge points as its gradient does.

The first read of the phase after a detection computes it and the energy. With
`LsdEL QFSt Odd`, release bindings and `cell` 8, on four cores of a cloud
machine (2026-12-28):

| Image | Detection | Phase arrows, first | Again | Gradient arrows |
| --- | --- | --- | --- | --- |
| windmill | 42 ms | 5 ms | 2 ms | under 1 ms |
| windmill scaled to 2.2 MP | 650 ms | 72 ms | 30 ms | 7 ms |

The values at single points of a line, and a profile with another sampling:

```python
# (len(offsets), len(positions)), float64
values = session.line_samples(0, [0.0, 10.0, 20.0], [-2.0, 0.0, 2.0])
mean, deviation = session.profile(
    0, [-2, 0, 2], step=0.5, interpolation="bicubic"
)
```

A position is a distance in pixels from the line's first end point towards its
second, an offset one along its normal. A value is NaN where the interpolation
cannot read the image. `profile` takes a sample every `step` pixels, 1 by
default, and both take `interpolation`, `bilinear` by default, `layer` and
`move`.

A move shifts the line along its normal, rotates it by `rotate` degrees about
its center, clockwise on screen, and then moves the first end point by `start`
and the second by `end` along the line. Positive values move an end from the
first point towards the second, so a positive `end` lengthens the line and a
positive `start` shortens it. `set_line` turns the normal so that it is
perpendicular to the new line, on the side it was. A change that leaves no line
of a finite length is refused.

`session.previous_lines` are the lines before the last step, for a comparison,
and `None` where there is no step to undo.

A detection starts anew, and `session.repeat_steps()` runs the tool steps of the
dropped history again, in order and as steps; `session.repeatable` names them.
Moves, set lines and tool runs that read a selected line (`view.selected`) are
left out, as a line's number means another line afterwards. Each repeated tool
makes a step, one that changes nothing too. The first tool that fails stops the
repetition, and the steps made before it stay.

The steps are repeated once: after `repeat_steps()`, whether it succeeded or a
tool stopped it, `repeatable` is empty until the next detection, or until every
step it made is undone. A history without a tool step of its own -- that of a
second detection, or one of repeated steps alone, all of them or some -- leaves
the earlier steps to be repeated. A tool run after a repetition makes the whole
history the new steps to repeat. A new image drops them.

```python
session.run_tool("Join broken lines")
session.set_parameters({"edge_min_pixels": 20})
session.detect()
session.repeatable  # ["Join broken lines"]
session.repeat_steps()
```

Each change is a step, named by the line's index. A move by nothing, and end
points a line has already, are none. At least the last 50 steps can be undone.
A new image, other preprocessing, another detector, a changed parameter and a
`detect()` drop the lines and their steps.

`script()` returns Python source that loads the image from a path to be filled
in, sets the preprocessing and the parameters that differ from the detector's
defaults, detects and repeats every step. It cannot repeat added noise, which is
random, and says so in a comment. It does not add [tools](#tools) either: a
comment says which to add before the line that runs one.

A faulty call raises `AnalyzerError` and leaves the session as it was, except
that a detection which fails inside the detector leaves no lines. Every array the
session hands out is a copy of its own.

### Changes and threads

Each public call of a session runs alone, whatever thread makes it, and
`session.lock` holds the session over several:

```python
with session.lock:
    session.set_parameters({"edge_min_pixels": 20})
    lines = session.detect()
```

Every call that changes the session raises `session.revision` by one and tells
the subscribers:

```python
stop = session.subscribe(lambda change: print(change.revision, change.parts))
session.move_line(0, shift=1.0)  # 7 frozenset({'lines'})
stop()
```

`change.parts` holds what changed: `image`, `settings` (preprocessing, detector
and parameters), `detection`, `lines` (a step, an undo or a repetition), `truth`,
`tools` and `results` (what [the tools show](#what-a-tool-shows)). `change.keeps_selection` says that a view may keep a selected line:
the lines are the same, or were changed in place with their number kept. A call
that changes nothing reports nothing. A listener runs in the thread that made
the change, while that thread holds the lock, so it has to be quick; what it
raises is logged, and the call succeeds. `change.from_listener` says that a
listener made the change while it was being told of another one; a front end
tells that even to the page whose request started it.

### Saving results

```python
Path("lines.csv").write_text(session.csv())
before = session.match_ground_truth()
session.run_tool("Optimize position")
Path("analysis.txt").write_text(session.latex(before, session.match_ground_truth()))
```

`csv()` writes `x1,y1,x2,y2,normal_x,normal_y`, every number with all of its
digits, and `latex(before, after)` the tables of the application's Ground Truth
Inspector: the lines of the earlier matches, those of the later ones and, where
both have as many, the changes of the errors. The front ends save what these
write.

## Ground truth

What the evaluation against ground truth does is specified in
[the analyzer evaluation spec](../../openspec/specs/analyzer-evaluation/spec.md).

A session holds the ground truth lines of its image, to measure the detected
lines against:

```python
session.load_ground_truth(Path("truth.csv").read_bytes())
session.ground_truth_images  # ["a.png", "b.png"]
session.select_ground_truth("a.png")
session.ground_truth  # float64, (n, 4): x1, y1, x2, y2 in pixels
session.ground_truth_image  # "a.png"
session.clear_ground_truth()
```

`load_ground_truth` takes the content of a file, `bytes` or `str`, never a path.
It is read by
[`le_algorithm.parse_ground_truth`](../../libs/algorithm/python/README.md), with
its formats and bounds: a file with a bad line or past a bound is refused whole,
as is one without a line, and the ground truth there was stays. The coordinates
are pixels of the prepared image.

The one image of a file is chosen at once; a file of several waits for
`select_ground_truth`, and `ground_truth` is `None` until then. A file without
names has the one name `""`. Ground truth stays when another image is loaded.

Normalized coordinates are converted while the file is loaded, which needs an
image for its rows:

```python
session.load_ground_truth(data, {})  # the defaults
session.load_ground_truth(data, {"reduced_scale": 8})
```

The values are `image_width` and `image_height` (16384), `reduced_scale` (16)
and `offset` (0.5) of `le_algorithm.NormalizedGroundTruth`, which is taken too.
The rows are those of the prepared image at that time: a later image or scale
does not convert them again.

### Scores

```python
result = session.evaluate()  # threshold=5.0, from 0.5 to 50 pixels
result.precision, result.recall, result.f1
result.sap  # the mean F1 at 5, 10 and 15 pixels
result.true_positives, result.false_positives, result.false_negatives
result.truth_count  # truth lines of the chosen image
result.line_truth  # int32, (lines,): the truth line of each line, or -1
result.truth_line  # int32, (truth_count,): the line of each truth line, or -1
```

The scores are those of `le_algorithm.AccuracyMeasure`: one line is paired with
one truth line, the nearest pair first, where the mean distance of their end
points is at most `threshold`. `sap` has its own thresholds, whatever
`threshold` is.

`evaluate` needs ground truth with a chosen image and a detection, and says
which is missing. A detection that found no line is scored. More than 20,000,000
pairs of a truth line and a line are refused.

### Matches

```python
found = session.match_ground_truth()  # distance=1.5, angle=4.0, error=1.0
found.pairs  # int32, (k, 2): truth line and line of each match
found.values  # float64, (k, 5), the values of each match
session.match_ground_truth(distance=3, error=None)  # without the error check
session.compare_to_truth(0, 4)  # float64, (5,): truth line 0 and line 4
```

This is the matching of the application's Ground Truth Inspector,
`le_algorithm.match_ground_truth`: every line that passes all set checks matches
a truth line, so a line can match several truth lines and a truth line several
lines. The matches are in the order of the truth lines, and for each in the
order of the lines. `None` leaves a check out, and at least one has to stay.

| Check | Range | A line passes when |
| --- | --- | --- |
| `distance` | 0 to 500,000 pixels | both its end points lie that close to the infinite truth line |
| `angle` | 0 to 180 degrees | its orientation differs that little, whichever way the two point |
| `error` | 0 to 500,000 pixels | its error value is that small |

The five values are:

| Column | Value |
| --- | --- |
| 0 | error value: the mean distance of the line to the infinite truth line, weighted by the parts for a line that crosses it |
| 1 | angle between the orientations in degrees, 0 to 90 |
| 2 | length of the truth line minus that of the line |
| 3 | distance of the line's first end point to the infinite truth line |
| 4 | that of its second end point |

`match_ground_truth` gives the two distances without sign. `compare_to_truth`
takes any truth line and any line, matched or not, and gives them signed. Its
error value is NaN where both ends of a crossing line project onto the crossing
point; no line with such a value passes the error check.

More than 20,000,000 pairs of a truth line and a line, or more than 1,000,000
matches, are refused.

## Detectors

`DETECTORS` names the built-in detectors, those of `le_lsd` in double precision:

- `LsdBurns`, `LsdCC`, `LsdCP`, `LsdEL`, `LsdEP`, `LsdFBW`, `LsdHoughP`;
- `LsdED`, `LsdES` and `LsdHough`;
- `LsdEL` with other edges than the Sobel gradient's: `LsdEL QFSt Odd`,
  `LsdEL SQ Odd`, `LsdEL SQF Odd`, `LsdEL SQLGF Odd`, the same four ending in
  `Even`, `LsdEL PCLG`, `LsdEL PCSQ`, `LsdEL PCLSq`, `LsdEL PCLSqf`,
  `LsdEL RMG` and `LsdEL RCMG`.

A session can be given further ones:

```python
import le_lsd
from lsfm_analyzer import Session

session = Session()
session.add_detector("My detector", le_lsd.LsdCC_f64)
session.detectors  # the built-in names, then "My detector"
session.set_detector("My detector")
session.presets  # [], or those of "fast", "balanced", "accurate" it has
session.has_profile  # False
```

`add_detector(name, factory)` takes a callable that gives a new
`le_lsd.LsdBase_f64` on every call, such as a detector's class. A built-in name
is refused, and a name added before is replaced. `presets` lists the presets the
preset file has for the chosen detector under its name: `LsdED`, `LsdES` and
`LsdHough` have none. A detector has a profile where the part of its name before
a space is one the profiles of `le_algorithm` know.

The script of an added detector says where it has to be added.

### Color

`LsdEL RCMG` reads the colors of the image, every other detector its gray values,
and so do the layers of the input, the tools and the profiles.
`session.reads_color` tells whether the chosen detector reads color. It detects
on the colors of an RGB array or a color image file, with scale, noise and blur
applied to them as to the gray image; an alpha channel is dropped. On an image
without colors, a gray array or a file of gray values, it raises
`AnalyzerError`. The colors get their own noise, drawn when such a detector
first needs it and kept until the image, the scale or the noise changes.
`prepared_image` is the gray image whatever the detector.
`session.has_colors` tells whether the loaded image has colors, and
`session.prepared_colors` gives them, `(h, w, 3)` in RGB, with scale, noise and
blur applied.

## Edge segments and the line graph

A detector that links edge pixels into segments before it fits lines, `LsdEL`,
`LsdEP`, `LsdED` and `LsdES` among them, has the layer `edge_segments` besides
its image layers: at each pixel the index of the segment it belongs to, -1
outside every segment. As a picture, neighboring segments of the list get
different colors.

`session.line_graph()` says which lines are connected, with
`le_lsd.LineGraphBuilder` and its default settings:

```python
graph = session.line_graph()
graph.positions  # (n, 2), the image position of each node
graph.types  # one name per node: "Endpoint", "Bend", "Corner", "L", "T", ...
graph.links  # (k, 4), per line at a node: the node, then the line's point there
```

An `Endpoint` is where a line ends and meets no other, a `Bend` or `Corner`
joins two pieces of one edge, and `L`, `T`, `Y`, `X` and `Multi` are junctions
of different edges. After a detection the graph is built from the detector's own
data; once steps have changed the lines, from the lines and the gradient of the
prepared image. The library's [line graph
report](../../docs/results/line-graph.md) says how good the
junctions are.

## Comparing detectors

`compare` runs several detectors on the prepared image of a session, each in a
fork of it, so the session, its lines and its values stay:

```python
from lsfm_analyzer import Candidate, compare

entries = compare(
    session,
    ["LsdCC", Candidate("LsdEL", preset="accurate")],
    repeats=3,  # the shortest of three times, at most 100
)
for entry in entries:
    entry.candidate.detector, entry.parameters, entry.error
    entry.lines, entry.length, entry.seconds  # (n, 6), pixels, seconds
    entry.evaluation  # the scores above, None without chosen ground truth
    entry.coverage  # the scores by length, None likewise
```

Without candidates, every detector of the session runs. A candidate starts with
the values the session holds for its detector, then takes its `preset` and its
`values`. Every candidate reads the same prepared image, with the same noise.
The forks are made before the first detector runs, so a session that changes
meanwhile does not change the comparison. A detector that fails, such as
`LsdEL RCMG` on a gray image, has an entry whose `error` says why.
`progress(done, total, entry)` is called after each one, and `cancelled()` is
asked before each one and each repeated run; once it is true, the entries so far
are returned.

`session.fork(detector=None)` gives the further session itself, to try a
detector without losing the lines.

### Coverage

`coverage(lines, truth, max_distance=2.0, max_angle=10.0)` gives the
`precision`, `recall` and `f1` of `le_algorithm.CoverageMeasure`, which counts
the length that lines and truth lines share, and the lengths of both sets. A
line found in pieces counts for what the pieces cover. The truth has to mark
every line: otherwise each other line a detector finds counts against its
precision. The sets may make at most 20,000,000 pairs.

A comparison reads the session in one step and then runs without
`session.lock`, so a live view keeps answering.

The spec
[`analyzer-comparison`](../../openspec/specs/analyzer-comparison/spec.md)
states what this promises.

## Two pictures: matching and 3D lines

A `Pair` holds two pictures of one scene, one `Session` each, the matches
between their lines, a calibration and the 3D lines made of them:

```python
from lsfm_analyzer import Calibration, Pair

pair = Pair("LsdCC")
pair.left.load_image(left_bytes)  # each side is a full Session
pair.right.load_image(right_bytes)
pair.detect()

found = pair.match("lbd", ratio=0.9)
found.pairs, found.distances  # (k, 2) rows of the lines, (k,)

pair.set_calibration(Calibration.middlebury(calib_bytes))
lines3d = pair.reconstruct()
lines3d.segments  # (n, 6): x1, y1, z1, x2, y2, z2
lines3d.matches  # (n,): the match each line was made of
lines3d.skipped  # {match: "epipolar" or "behind"}
pair.matches_csv(), pair.lines3d_csv(), pair.lines3d_obj()  # text
```

### In the browser

The [web server](#web-server) has a second page for a pair, `/pair`, which the
two links at the top of each page switch to. Hand the server a script's pair and
its page opens on it:

```python
from lsfm_analyzer.server import show

show(pair=pair)  # look, match and edit in the browser; Ctrl+C to go on
print(pair.matches)  # what was done on the page is here
```

The page shows the two pictures side by side with their matched lines, the 3D
lines below, and the settings of each picture's detector:

- **Pictures.** Choose or drop one picture per half. Both zoom and pan together.
  A click selects a line and its partner, and the links of the matches can be
  hidden.
- **Matching.** **Match** runs the chosen matcher with the values under
  **Values**. **Remove match** ends the selected one. To join two lines, click
  one in each picture, with Shift if the second has a match, and press
  **Join the two lines**.
- **Calibration and 3D lines.** Under **Calibration**, enter the values of a
  rectified pair or choose a Middlebury `calib.txt`, then **Reconstruct**. A
  drag turns the 3D lines, Shift-drag moves them and the wheel zooms; a click
  selects the match of a line. They are colored by depth or by the match's
  descriptor distance. **L** and **R** mark the two cameras.
- **Export.** The matches as CSV, the 3D lines as CSV or OBJ.

The parts can be used on their own, in a [page](#in-a-page) as `lsfm-matches`
and `lsfm-lines3d`, and in a [notebook](#in-a-notebook) as `MatchesView` and
`Lines3DView`.

### Matchers

| Name | How it matches | Values besides `min_length` (15) |
| --- | --- | --- |
| `lbd` (default) | LBD descriptors, each line the other's best, after a common rotation | `max_distance` 0.6, `ratio` 0.95, `rotation` |
| `pairwise` | The largest group of candidates whose lines lie to each other alike ([`PairwiseLineMatcher`](../../libs/lfd/README.md)) | `neighbors` 2, `rotation` |
| `graph` | LBD of each line and of its neighborhood (`LineGraphMatcher`) | none |
| `stereo` | Rectified pairs at one preprocessing scale only: the same rows, further left in the right picture (`StereoLineFilter`) | `angle` 10°, `overlap` 0.5, `max_disparity` 0 (no limit), `max_distance` 0.6 |

`pair.matchers()` lists them with their values, ranges and descriptions. Lines
shorter than `min_length` pixels are not matched. Each line is in one match at
most. `set_matches`, `add_match` and `remove_match` change the matches by hand,
or take those of a matcher of your own.

On the 15 Middlebury training scenes, `stereo` matched best on these rectified
pairs (91 % correct, 77 % of the findable lines), `lbd` is the default because
it assumes nothing about the two pictures. The
[report](../../docs/results/stereo-lines.md) has all
numbers.

One matching compares at most 25,000,000 pairs of lines, and `pairwise` takes
at most 10,000 candidates. A matching reads the lines and pictures in one step
and runs without `pair.lock`; if a side's lines change meanwhile, it fails
rather than keep matches of lines that are gone.

### Calibration and 3D lines

`Calibration(left, right)` takes two `le_geometry.Camera_f64`. Their intrinsics
are those of the pictures as loaded; a session's `scale` is taken into account.
`width` and `height`, 0 by default, are the picture size the intrinsics belong
to, and a picture of another size is refused. `Calibration.rectified(focal=...,
cx=..., cy=..., baseline=...)` describes a rectified pair, and
`Calibration.middlebury(data)` reads a Middlebury `calib.txt`. The baseline
sets the unit of the 3D lines. Their axes are those of the world the two
cameras are placed in; for a rectified pair these are the left camera's: x to
the right, y down, z forward. The pair keeps a copy of the calibration, so a
camera changed afterwards counts only once the calibration is set again.

Each 3D line is where the planes through a camera and its image line cut
(`le_geometry.StereoPlane_f64`). Its ends cover what either picture shows. A
match gets no line, and `skipped` says why:

- `"epipolar"`: in one of the pictures the line lies within `min_angle` (5°) of
  its epipolar line, a row of a rectified pair, so its depth is open. A smaller
  `min_angle` gives more lines with larger errors.
- `"behind"`: the line would not be in front of both cameras, as for a wrong
  match.

### What keeps and drops the results

| Change | Matches | 3D lines |
| --- | --- | --- |
| A line is moved, or detection gives the same lines again | kept | dropped |
| Lines are added or removed, another detection, another picture | dropped | dropped |
| Another calibration | kept | dropped |

`pair.subscribe(listener)` reports a `PairChange` with the parts that changed:
`left`, `right`, `matches`, `calibration` and `lines3d`.

The spec [`analyzer-stereo`](../../openspec/specs/analyzer-stereo/spec.md)
states what this promises.

## Parameter search

`search_parameters` tries values of a detector's parameters and scores each
configuration against ground truth, with `le_algorithm.ParamOptimizer`:

```python
from lsfm_analyzer import Range, search_parameters, search_space

found = search_parameters(session, samples=200)  # the chosen detector
found.best.values, found.best.score, found.best.lines
found.apply(session)  # chooses the detector and sets the values

space = {"edge_min_pixels": Range(5, 50, 5), "nms_th_low": Range(0.01, 0.1, 0.01)}
found = search_parameters(session, space, strategy="grid", metric="recall")
```

| Value (default) | Meaning |
| --- | --- |
| `space` (`search_space(detector)`) | the ranges by parameter name; other parameters keep the session's values |
| `detector` (the chosen one) | the detector to search |
| `images` (the session's image) | pairs of an image and its truth lines, rows `x1, y1, x2, y2`; a configuration scores the mean over them |
| `strategy` (`random`) | `random` tries `samples` configurations from `seed`, `grid` every step of every range |
| `samples` (100), `seed` (42) | of a random search; a seed of 0 gives a new one each time |
| `metric` (`f1`) | or `precision`, or `recall` |
| `measure` (`endpoints`) | whole lines by their end points, as `evaluate` does, or `coverage` by length |
| `threshold` (5) | the end point distance of a pair in pixels |

`found.baseline` is what the session's own values score: the search did better
where `found.best.score` is higher. A random search of a few hundred samples can
miss values near the ends of a range.

`found.trials` holds every configuration that ran, the best first, with
`values`, `score`, `precision`, `recall`, `f1` and the mean count of `lines`.
A configuration the detector refuses is counted in `found.failed`, with the
first reason in `found.error`. `progress(done, total, best_score)` is called
after each configuration. `cancelled()` is asked before each detection; once it
is true, the search gives the configurations it ran on every image, and
`found.cancelled` says so. A front end that runs the search on its own thread
passes `threading.Event().is_set`.

A range is `Range(low, high, step)`. The parameter's type says how it is read: a
whole number takes whole values, a switch tries both, and text cannot be
searched. A search takes at most 100,000 configurations.

The default spaces are those of
[`lsd_search_spaces.json`](../../resources/presets/lsd_search_spaces.json), which
the preset optimizer searches too. `LsdED`, `LsdES`, `LsdHough` and added
detectors of other names have none, so their space has to be given.

A search for the best scores on one image fits that image. To find settings for
a kind of image, give several of them in `images`.

On York Urban a search of 500 sets beats the "balanced" presets in F1 by 0.03
to 0.08 when the number of lines does not matter, and not at all with at most
400 lines per photo: see the
[parameter search report](../../docs/results/parameter-search.md).

A search reads the session when it starts and then runs without
`session.lock`, so a live view keeps answering.

The spec
[`analyzer-parameter-search`](../../openspec/specs/analyzer-parameter-search/spec.md)
states what this promises.

## Profiles

A profile sets a detector's main parameters from four values of 0 to 100,
`detail`, `gap_tolerance`, `min_length` and `precision`, and two factors on the
thresholds, `contrast_factor` (0.1 to 2) and `noise_factor` (0.5 to 2). It is
`le_algorithm.DetectorProfile`'s, and the image can suggest one:

```python
found = session.suggest_profile()  # of the prepared gray image
found.contrast, found.noise_level, found.edge_density, found.dynamic_range
session.apply_profile(
    detail=found.detail,
    gap_tolerance=found.gap_tolerance,
    min_length=found.min_length,
    precision=found.precision,
    contrast_factor=found.contrast_factor,
    noise_factor=found.noise_factor,
)
session.apply_profile()  # all in the middle: the "balanced" preset
```

A value not given is in the middle, a factor 1. `apply_profile` sets the
parameters the detector has and drops the lines; the others keep their values.
For an `LsdEL` variant the values are carried over to its own `balanced` preset,
with `le_algorithm.PresetStore.carry_over`, and `grad_kernel_size`, the size of
its filter, stays. A value outside its range is refused, and so is a detector
without a profile (`has_profile`).

## Tools

What a tool may do, show and follow is specified in
[the analyzer tools spec](../../openspec/specs/analyzer-tools/spec.md).

A tool is a Python class that reads the lines of a session and returns new ones,
[something to show](#what-a-tool-shows), or both. The session makes new lines of
a run one step, which `undo` takes back. A tool returns data
and never draws: a front end builds its controls from the values it declares.
This one keeps the lines longer than a value:

```python
from pathlib import Path

from lsfm_analyzer import Lines, Number, Tool, ToolView
from lsfm_analyzer.widget import AnalyzerWidget


class Longer(Tool):
    """Keep the lines longer than a value."""

    name = "Keep longer lines"
    length = Number(20.0, "The length a line has to exceed.", minimum=0.0)

    def run(self, view: ToolView) -> Lines:
        lines = view.lines
        across = lines[:, 2:4] - lines[:, :2]
        return Lines(lines[(across**2).sum(axis=1) > self.length**2])


widget = AnalyzerWidget(Path("resources/windmill.jpg"))
widget.session.add_tool(Longer)
widget.session.run_tool("Keep longer lines", {"length": 30.0})  # the views follow
```

`add_tool` takes a `Tool`, or a subclass of it that takes no argument. It
replaces an added tool of the same name; the
[built-in ones](#built-in-tools) stay as they are. `tools()` lists each tool
with its `name`, `tab`, `description` and `parameters`, the built-in ones first.
Those are in the tab `lines`, an added tool in `tools` unless its class says
otherwise. The description is the class's docstring unless `description` is set.

The values are class attributes, and `self.<name>` in `run` is the value of this
run:

| Description | Value |
| --- | --- |
| `Number(default, description, minimum=None, maximum=None)` | a finite number, `float` |
| `Integer(default, description, minimum=None, maximum=None)` | a whole number, `int` |
| `Flag(default, description)` | a switch, `bool` |
| `Choice(default, choices, description)` | one text of a list, `str` |

A session runs a shallow copy of the tool, so what a run assigns to itself does
not stay for the next one.

`run` gets a `ToolView`: `lines`, `(n, 6)`; `image`, the prepared image;
`selected`, the row of the selected line or `None`; `layers`, the names of the
detector's layers; `layer(name)`; and `parameters`, the values of the detector's
parameters by name. Every array is a copy. It returns `None`
to change and show nothing, a [result to show](#what-a-tool-shows),
`Lines(array)`, or a list of these with `Lines` once at most. `Lines` takes an
array of shape `(n, 6)`, whose normals are perpendicular to their lines and are
brought to length 1, or `(n, 4)`, the end points alone. A line of end points
runs from the first point to the second and gets the library's normal for them,
`(-dy, dx)` divided by its length. All numbers are finite, and no normal and no
line of end points has length 0.

`run_tool(name, values=None, *, selected=None)` returns what the run shows
besides lines. It raises `AnalyzerError` naming the tool, and leaves lines and
results, if a value is of the wrong kind or range, the tool fails, or it returns
something else or too much.

### What a tool shows

A tool shows data, which a front end draws: [the page does](#running-tools), and
a script and the [requests](#requests) have it too.

```python
import numpy as np

from lsfm_analyzer import Plot, Series, Table, Tool, ToolView


class Lengths(Tool):
    """List the length of every line."""

    name = "Line lengths"

    def run(self, view: ToolView) -> list[Table | Plot]:
        lines = view.lines
        lengths = np.hypot(*(lines[:, 2:4] - lines[:, :2]).T)
        rows = np.arange(len(lines))
        return [
            Table({"line": rows, "length": lengths}, title="Lengths"),
            Plot(Series(rows, lengths, style="bars"), x_label="line", y_label="px"),
        ]


session.add_tool(Lengths)
table, plot = session.run_tool("Line lengths")
session.tool_results  # {"Line lengths": (table, plot)}
```

| Result | Holds | At most |
| --- | --- | --- |
| `Table(columns, title="")` | named columns of one length, each numbers or texts | 32 columns, 50,000 rows, 1,000,000 characters of text |
| `Plot(series, title="", x_label="", y_label="")` | one `Series(x, y, name="", style="line")` or a list; `style` is `line`, `points` or `bars`, a NaN leaves a gap | 16 series, 100,000 points |
| `Picture(pixels, title="")` | 8-bit gray values `(h, w)` or RGB `(h, w, 3)` | 16 MiB |
| `Marks(points=None, segments=None, labels=(), color=None, title="")` | `(n, 2)` points, `(n, 4)` segments and `(x, y, text)` labels on the image, `color` as `#rrggbb` | 100,000 points and segments, 1,000 labels |

A title, a name and a label have at most 200 characters. One run returns at most
8 results of at most 32 MiB together. Positions are pixels of the prepared
image, as those of the lines.

`session.tool_results` keeps each tool's latest results, by tool name. A run of
a tool without results removes its own, and whatever changes or drops the lines
removes those of the other tools: they were made of other lines. A run that
shows something raises the session's revision with `results`.

A tool whose class sets `follows = True` shows something about the selected
line: a front end runs it again when the selection or the lines change. It
returns no `Lines`, and the session does not keep what it shows, as that belongs
to the selection of whoever ran it.

### Built-in tools

| Tool | What it does |
| --- | --- |
| `Flip normals` | Gives every line the opposite normal and swaps its end points. |
| `Flip direction` | Swaps the end points and keeps the normal. |
| `Optimize position` | Moves and turns lines to the highest mean Sobel magnitude of the prepared image, with `le_algorithm.PrecisionOptimize`. |
| `Join broken lines` | Joins nearly collinear lines, with `le_algorithm.LineContinuityOptimizer`. |
| `Filter by significance` | Removes the lines that noise would give as well, by their number of false alarms. |

```python
session.run_tool("Optimize position", {"shift": 2.0, "selected_only": True}, selected=0)
session.run_tool("Join broken lines", {"use_gradient": True, "max_dist": 40.0})
session.run_tool("Filter by significance", {"mode": "best", "count": 100})
```

| Tool | Value (default) | Meaning |
| --- | --- | --- |
| `Optimize position` | `shift` (1), `rotation` (1) | how far a line may move, in pixels and degrees either way |
| | `search` (`l-bfgs-b`) | `bfgs`, `l-bfgs-b` or `cg`; bindings built without `--//tools/bazel/features:cppoptlib=true`, as the released ones, have `l-bfgs-b` alone, and ones with it start at `bfgs` |
| | `interpolation` (`bilinear`) | `nearest`, `nearest_round`, `bilinear` or `bicubic`; the nearest ones seldom move a line |
| | `selected_only` (false) | the selected line alone; without one the run is refused |
| | `source` (`sobel`) | the linear Sobel magnitude, or `mag`, the detector's layer |
| | `auto_rotation` (false) | turn by at most `atan(1 / floor(k / 2))` degrees for the detector's `grad_kernel_size` `k`, in place of `rotation`; refused for a detector without one |
| | `step` (1), `points` (0), `fast` (false) | pixels between two samples along a line, or `points` samples in its place; `fast` reads at whole pixels |
| | `stop` (`delta`), `stop_delta` (1e-7), `max_iterations` (0) | stop where the value or the `gradient` changes less than `stop_delta`, after `max_iterations` at most, 0 for the library's limit |
| `Join broken lines` | `max_dist` (20) | the largest distance between two ends, in pixels |
| | `angle_error` (5), `distance_error` (3) | the largest angle in degrees, and distance beside each other in pixels |
| | `parallel_error` (10) | the largest gap along the lines without the gradient, in pixels |
| | `merge` (`endpoints`) | from one outermost end to the other, or `average` |
| | `use_gradient` (false) | join across a larger gap too where the gradient along it is strong |
| | `accuracy` (2), `threshold` (50) | with the gradient: pixels between samples, and the least mean Sobel magnitude; a step of one gray value has 4 |
| `Filter by significance` | `measure` (`contrast`) | by the smallest magnitude along a line, or by `orientation`, the gradients that agree |
| | `mode` (`threshold`) | keep the lines at or above `threshold`, or the `count` `best` ones |
| | `threshold` (0), `count` (50) | a line's value is `-log10` of its number of false alarms |
| | `tau` (22.5), `p` (0.125) | for `orientation`: the angle tolerance in degrees, and the chance of agreeing |

`Optimize position` and a join read the linear Sobel magnitude of the prepared
image, so that both mean the same with every detector: the layer `mag` of most
detectors here holds the squared magnitude. `Optimize position` reads that layer
instead on request. The filter's `contrast` reads the
detector's layer `qmag`, `nmag` or `mag`, the first it has, else that Sobel
magnitude; it judges by the order of the values, which squaring keeps. The significance of a line depends on all the lines
there are. `orientation` counts the better of a line's two sides, as the side a
detector's normals point to differs.

A joined line's normal points to the side the normal of its first line did.
Lines that are not joined, and lines a filter keeps, stay as they are; the lines
kept stay in their order.

### Tools of installed packages

The [web server](#web-server) and the [notebook widget](#notebook-widget) add to
the session they show the tools that installed packages declare as entry points
of the group `lsfm_analyzer.tools`; a script adds them with
`add_installed_tools(session)`. A
package's `pyproject.toml` names the class:

```toml
[project.entry-points."lsfm_analyzer.tools"]
longer = "my_package.tools:Longer"
```

A tool that cannot be loaded or added is logged with its entry point's name and
left out. A tool the session was given under the same name stays. No request adds
a tool or carries code to run.

### Detectors of installed packages

The web server adds [detectors](#detectors) the same way, from the entry points
of the group `lsfm_analyzer.detectors`. The entry point's name is the name to
choose the detector by, and its object is what `add_detector` takes:

```toml
[project.entry-points."lsfm_analyzer.detectors"]
"My detector" = "my_package.detectors:MyDetector"
```

They follow the built-in ones in the order of their names. One that cannot be
loaded or added, such as one under a built-in name, is logged and left out. No
request adds a detector. A session of a script or a notebook takes detectors
from `add_detector` alone.

The wheel `lsfm-contrib` declares three detectors that are not MIT licensed, so
installing it is the choice to use them; check [its
licenses](../../docs/BAZEL.md#the-contrib-wheel) first:

| Name | Class |
|------|-------|
| `LsdFGioi` | `le_lsd_contrib.LsdFGioi_f64` |
| `LsdEDLZ` | `le_lsd_contrib.LsdEDLZ_f64` |
| `LsdEL SUSAN` | `le_lsd_susan.LsdELSusan_f64` |

They have presets and profiles like the built-in ones.

## Requests

A host that cannot call Python objects, such as a notebook widget or a
WebSocket server, talks to the session through a `RequestHandler`:

```python
from lsfm_analyzer import RequestHandler, Session

handler = RequestHandler(Session())
header, buffers = handler.handle({"op": "load_image"}, [image_file_bytes])
header, buffers = handler.handle({"op": "detect", "layers": ["mag"], "id": 1})
```

A request and its answer are a header and a list of buffers. The header is a
dict that JSON can write; the handler does not parse or write JSON itself. A
buffer is a bytes-like object. An array in a buffer lies in C order, its numbers
**little-endian**.

A request's header holds `op`, the operation's fields and, optionally, `id`, a
text or a whole number up to 2^53, which the answer repeats. A field the
operation does not have is an error, and so is a wrong number of buffers.

An answer's header holds `status` and `arrays`:

| `status` | Meaning |
| --- | --- |
| `"ok"` | Done. The operation's fields are beside it. |
| `"error"` | Nothing was done as asked; `error` says why. |
| `"superseded"` | A detection that a newer one replaced; it did not run. |

`arrays[i]` describes `buffers[i]` with `name`, `dtype` (a NumPy name such as
`uint8` or `float64`) and `shape`. A layer has `lowest` and `highest` too, the
values that 0 and 255 stand for.

A number that JSON cannot write is the text `"NaN"`, `"Infinity"` or
`"-Infinity"` in a header. In a buffer it is the number itself: lines and
profiles can hold NaN.

### Operations

| `op` | Fields (optional in brackets) | Answer |
| --- | --- | --- |
| `load_image` | [`array`]; one buffer | |
| `examples` | | `examples`: `name`, `truth` (whether it has ground truth) each |
| `load_example` | `name` | |
| `image` | | array `image` |
| `prepared_image` | | `colored` (whether the image has colors), array `prepared_image` |
| `color_image` | | array `color_image`, `(h, w, 3)` in RGB |
| `preprocessing` | | `preprocessing`: `scale`, `noise`, `blur`, `interpolation` |
| `set_preprocessing` | [`scale`], [`noise`], [`blur`], [`interpolation`] | `preprocessing` |
| `detector` | | `detector`, `detectors`, `presets` (those it has), `profile` (whether it has one), `color` (whether it reads color) |
| `set_detector` | `detector` | `detector`, `presets`, `profile`, `color` |
| `parameters` | | `parameters`: `name`, `type`, `value`, `description` each |
| `set_parameters` | `values`, a dict by name | `parameters` |
| `reset_parameters` | | `parameters` |
| `apply_preset` | `preset` | `parameters` |
| `suggest_profile` | | `contrast`, `noise_level`, `edge_density`, `dynamic_range`, `detail`, `gap_tolerance`, `min_length`, `precision`, `contrast_factor`, `noise_factor` |
| `apply_profile` | [`detail`], [`gap_tolerance`], [`min_length`], [`precision`], [`contrast_factor`], [`noise_factor`] | `parameters` |
| `detect` | [`layers`], a list of layer names | `lines`, the count; array `lines`, then one per layer |
| `lines` | | `lines`, the count or null; `steps`, `repeatable`; array `lines` if there are any |
| `layers` | | `layers`: `name`, `description` each |
| `layer_image` | `layer` | one array of that name |
| `layer_value` | `layer`, `x`, `y` | `value` |
| `profile` | `line`, `offsets`, [`layer`], [`move`], [`step`], [`interpolation`] | arrays `mean`, `deviation` |
| `line_samples` | `line`, `positions`, `offsets`, [`layer`], [`interpolation`], [`move`] | array `values` of shape `(offsets, positions)`, `float64` |
| `csv` | | array `text`, the CSV of the lines in UTF-8 |
| `latex` | four buffers, `float64`: `before_values` (k, 5), `before_lines` (k, 6), `after_values`, `after_lines` | array `text`, the tables in UTF-8 |
| `surface` | `line`, [`shift`], [`rotation`], [`samples`], [`interpolation`], [`move`], [`layer`], [`step`], [`points`], [`fast`] | `value`, `best_shift`, `best_rotation` (degrees), `best_value`; array `values` of shape `(samples, samples)`, `float64`, rows rotations and columns shifts |
| `arrows` | [`cell`], [`threshold`], [`scaled`], [`source`]: `gradient`, `phase` or `phase_direction` | array `arrows` of shape `(n, 4)`, `float32`: `x1`, `y1`, `x2`, `y2` |
| `preview_line` | `line`, [`shift`], [`rotate`], [`start`], [`end`] | array `line` of shape `(6,)`; nothing changes |
| `move_line` | `line`, [`shift`], [`rotate`], [`start`], [`end`] | as `lines` |
| `set_line` | `line`, `endpoints`, a list `[x1, y1, x2, y2]` | as `lines` |
| `undo` | | as `lines` |
| `before` | | `lines`, the count or null; array `lines`, the lines before the last step, unless null |
| `repeat_steps` | | as `lines` |
| `steps` | | `steps`, the names of the steps, the oldest first; `repeatable`, those of the steps to repeat |
| `script` | | `script`, the Python source |
| `tools` | | `tools`: `name`, `tab`, `description`, `parameters`, `follows` each |
| `run_tool` | `name`, [`values`], [`selected`] | as `lines`, and `results`, what the run shows: see [below](#results-in-answers) |
| `tool_results` | | `tool_results`: `tool` and `results` each, what the session keeps |
| `load_ground_truth` | [`normalized`], a dict or null; one buffer | as `ground_truth` |
| `ground_truth` | | `images`, the names; `image`, the chosen one or null; `truth_count`, its lines or null; array `truth` of shape `(n, 4)`, `float64`: `x1`, `y1`, `x2`, `y2`, unless null |
| `select_ground_truth` | `name` | as `ground_truth` |
| `clear_ground_truth` | | as `ground_truth` |
| `evaluate` | [`threshold`] | `precision`, `recall`, `f1`, `sap`, `true_positives`, `false_positives`, `false_negatives`, `truth_count`; arrays `line_truth` of shape `(lines,)` and `truth_line` of shape `(truth_count,)`, `int32`, the partner's row or -1 |
| `match_ground_truth` | [`distance`], [`angle`], [`error`], null leaves a check out | `matches`, the count k; arrays `pairs` of shape `(k, 2)`, `int32`: truth row and line row, `values` of shape `(k, 5)` and `lines` of shape `(k, 6)`, `float64`: see [Matches](#matches) |
| `compare_to_truth` | `truth`, `line`, both rows | array `values` of shape `(5,)`, `float64`, the distances signed |
| `line_graph` | | `types`, one per node; arrays `positions` of shape `(n, 2)` and `links` of shape `(k, 4)`, `float64`: see [the line graph](#edge-segments-and-the-line-graph) |
| `search_space` | | `detector`; `space`, `low`, `high` and `step` by parameter name, or null for a detector without a default space |
| `start_comparison` | `candidates`, 1 to 200 dicts with `detector` and at will `preset` and `values`; [`repeats`], [`threshold`] | `job`, its number, and `total`: see [jobs](#jobs) |
| `start_search` | [`space`], [`strategy`], [`samples`], [`seed`], [`metric`], [`measure`], [`threshold`], as [`search_parameters`](#parameter-search) takes them | `job` and `total` |
| `job` | [`have`], how many entries of a comparison the lines are already held of | see [jobs](#jobs) |
| `cancel_job` | | |

`load_ground_truth` takes the content of a [ground truth](#ground-truth) file as
its one buffer, never a path. `normalized` holds any of `image_width`,
`image_height`, `reduced_scale` and `offset`; `{}` takes the defaults, and null
or no field means the file is in pixels.

A `repeat_steps` that a failing tool stops is answered with an error, although
the steps before it have changed the lines: ask for `lines` again.

`move` is a dict with any of `shift`, `rotate`, `start` and `end`: the profile,
the points or the surface are then sampled where that move would put the line. The `shift`
of `surface` itself is the range of the shifts, not a move; see
[Usage](#usage) for its values.

#### Jobs

A comparison and a search take far longer than a request may. `start_comparison`
and `start_search` check what they are given, fork the session and return; the
work then runs on a thread of its own, and requests keep being answered. Ask for
its progress with `job` and end it with `cancel_job`, which takes effect after
the detection that runs. A handler holds one job: starting another ends the one
before, and `RequestHandler.close()`, which the web server calls when a
connection ends and the widget when it is closed, ends the last one.

`job` answers `job`, null when none was ever started, and otherwise `kind`
(`comparison` or `search`), `state` (`running`, `done`, `cancelled` or
`failed`), `done`, `total`, `failure` (why it failed) and `current_image`, which
is false once the image or its preprocessing has changed since the start.

- A comparison answers `entries`, one per finished candidate: `detector`,
  `preset`, `parameters`, `count`, `length`, `seconds`, `evaluation`
  (`precision`, `recall`, `f1`, `sap`, or null without ground truth), `coverage`
  (`precision`, `recall`, `f1`, or null) and `error` or null. `first` is the
  `have` of the request, and the lines of the entry `i`, from `first` on, are the
  array `lines{i}` of shape `(n, 6)`, so that a front end asks for each entry's
  lines once.
- A search answers `best`, the best score so far, and `result`, null until it
  has ended: `detector`, `failed`, `refused` (the first refusal or null),
  `baseline` and the best 50 `trials`, each with `values`, `score`, `precision`,
  `recall`, `f1` and `lines`.

### Requests of a pair

A handler made with a [pair](#two-pictures-matching-and-3d-lines),
`RequestHandler(pair.left, pair)`, takes a `side`, `"left"` or `"right"`, in
every operation above; without one, the operation acts on the handler's session.
A newer `detect` replaces a waiting one of the same side only. These operations
act on both pictures and take no `side`:

| `op` | Fields (optional in brackets) | Answer |
| --- | --- | --- |
| `matches` | | see below |
| `match` | [`matcher`], `lbd` by default; [`values`], a dict of the matcher's [values](#matchers) | as `matches` |
| `set_matches` | one of `pairs`, a list of `[left, right]`; `add`, one `[left, right]`; `remove`, a left line | as `matches` |
| `set_calibration` | one of `rectified`, a dict with `focal`, `cx`, `cy`, `baseline` and optionally `cx_right`, `fy`, `width`, `height`; `middlebury`, the text of a `calib.txt`; `clear` | as `matches` |
| `reconstruct` | [`min_angle`] | as `matches` |
| `export` | `what`: `matches_csv`, `lines3d_csv` or `lines3d_obj` | array `text`, the file in UTF-8 |

`matches` answers with what lies between the pictures: `matcher`, its name or
null; `matches`, their count or null; `lines3d`, the count of 3D lines or null;
`size`, the `[width, height]` of the left picture as loaded, whatever its
preprocessing scale, or null;
`skipped`, a list of `[match, reason]`; `calibration`, null or `rectified`,
`focal`, `center`, `center_right`, `baseline`, `width`, `height` and `origins`,
where the two cameras stand; and `matchers`, each with its `name`,
`description` and `parameters`. Where there are matches, the arrays `pairs`
`(k, 2)`, `int32`, and `distances` `(k,)`, `float64`, come along, and where
there are 3D lines, `segments` `(n, 6)`, `float64`, and `segment_matches`
`(n,)`, `int32`, the match of each.

#### Results in answers

Each entry of `results` has `type` (`table`, `plot`, `picture` or `marks`) and
`title`. Its numbers are in the answer's arrays, which the entry names:

| `type` | Further fields |
| --- | --- |
| `table` | `columns`: each `name` with `texts`, a list, or `array`, the name of a `float64` array |
| `plot` | `x_label`, `y_label`, `series`: `name`, `style`, and `x` and `y`, names of `float64` arrays |
| `picture` | `array`, the name of a `uint8` array `(h, w)` or `(h, w, 3)` |
| `marks` | `color` or null, `points` and `segments`, names of `float64` arrays `(n, 2)` and `(n, 4)`, and `labels`: `x`, `y`, `text` each |

Each of a tool's `parameters` has `name`, `type` (`"float"`, `"int"`, `"bool"`
or `"str"`), `default`, `description`, `minimum`, `maximum` and `choices`, the
last three null where there is none. `values` of `run_tool` is a dict by name,
and `selected` the row of the selected line, null or -1 for none.

`load_image` takes an image as its one buffer, never as a path:

- the content of a BMP, GIF, JPEG, PNG, PPM, TIFF or WEBP file, with 8 bit per
  channel, when the request has no `array` field;
- raw pixels, with `"array": {"dtype": "uint8", "shape": [h, w]}` for gray
  values or `[h, w, 3]` for color in **RGB** order.

A color image becomes gray, and keeps its colors for [`LsdEL RCMG`](#color).

The `lines` array has the shape `(n, 6)`: `x1`, `y1`, `x2`, `y2`, `normal_x`,
`normal_y` in pixels of the prepared image. A front end that shows a layer
together with the lines names it in `detect`, so that both belong to the same
detection.

## Threading

A `RequestHandler` runs one request at a time, so `handle` may be called from
several threads. A request holds the session's lock, so a script or another
handler that shares the session changes nothing in between. A
[job](#jobs) works on forks of the session and does not hold it.

- Requests run in the order of the `handle` calls.
- A `detect` that is still waiting when a newer `detect` arrives is answered as
  superseded. This holds also when other requests lie between the two: they run
  in their order, and the newer detection sees every change they made. A read
  among them, such as `lines` or `layer_image`, then sees the state without the
  older detection, which is an error or "no lines" where a change had dropped
  them.
- A detection that runs is not stopped; the detectors offer no way to.
- A `detect` that is faulty in itself, such as one with an unknown field,
  replaces none. One that names a layer the chosen detector lacks does, and is
  then answered with an error: which layers there are is known only at its turn.

Nothing is superseded unless requests wait: a host that calls `handle` from one
thread only runs every detection. A host that hands requests to other threads
decides their order by the order of its `handle` calls, so it must not let two
of them race.

## Web server

The server carries the requests over a WebSocket, for a browser or another
client on the same machine. With the wheel installed, `lsfm-analyzer` starts it.
In a checkout, one command builds the app with its bindings and starts it:

```bash
bazel run --config=release //python/lsfm_analyzer:app
```

The options below go after `--`, as in
`bazel run --config=release //python/lsfm_analyzer:app -- --port 0 --no-browser`.
Without `--config=release` the bindings are built unoptimized and every step is
much slower. Without Bazel's run, on bindings built once:

```bash
python3 -m tools.ci.targets run bindings-env
PYTHONPATH=python uv run python -m lsfm_analyzer.server
```

It prints the address of its page, `http://127.0.0.1:8765/#token=...`, and
opens it in a browser. Ctrl+C ends it, after a request that is running.

The browser is not given that address, which would put the token on a command
line that other users of the machine can read. It opens a file in a temporary
directory of your own, which leads it to the page and is removed when the server
ends. A browser that cannot read the temporary directory, as some packaged ones
cannot, needs the printed address instead.

| Option | Meaning |
| --- | --- |
| `--port PORT` | The port, 8765 by default; 0 picks a free one. |
| `--allow-origin ORIGIN` | Let pages of this origin connect too, such as `http://localhost:8000`; may be repeated. |
| `--no-browser` | Only print the address. |

`/`, `/pair` and `/viewer.js` are the files `index.html`, `pair.html` and
`viewer.js` in `static/`, and 404 where there is none. Pages of an allowed origin may load `viewer.js`.

From Python, such as a test or a notebook, the server runs in a thread of its
own:

```python
from lsfm_analyzer.server import BackgroundServer

with BackgroundServer(port=0) as server:
    print(server.page_url)  # server.url, server.port and server.token too
```

Under Bazel, depend on `//python/lsfm_analyzer:server`.

### Live view of a script

What a followed session, its server and its pages do is specified in
[the live view spec](../../openspec/specs/analyzer-live-view/spec.md).

The web app is a classic one by default: every tab has a session of its own, and
nothing of a script can be reached. Hand the server a script's session, and the
pages are a live view of it:

```python
from pathlib import Path

from lsfm_analyzer import Session
from lsfm_analyzer.server import show

session = Session("LsdEL")
session.load_image(Path("resources/windmill.jpg").read_bytes())
session.detect()
show(session)  # look and tune in the browser; Ctrl+C to go on
print(session.steps, len(session.lines))  # what was done on the page is here
```

`show(session=None, *, port=8765, allowed_origins=(), open_browser=True)` serves,
prints the page's address, opens it and returns on Ctrl+C. In a notebook,
interrupting the kernel ends it. To keep running code while the page is open, use
the server itself, such as in an interactive interpreter:

```python
from lsfm_analyzer.server import BackgroundServer

server = BackgroundServer(session=session)
print(server.page_url)
session.move_line(0, shift=2.0)  # the page follows
server.stop()
```

- Every connection works on the one session. What one page does, the others and
  the script see; what the script does, every page shows.
- A page that is told of a change reads the session and never detects on its own:
  after `session.set_parameters()` it shows the new values and no lines, until
  the script or a person detects. A page that opens detects where there are no
  lines.
- A page's requests wait while the script holds `session.lock`, or runs a call.
  Do not call `server.stop()` while you hold it.
- The server adds the [installed tools](#tools-of-installed-packages) and
  detectors to the session under names it does not have.
- Whoever has the token works on the script's session, and reads its image.

A pair is followed the same way: `show(pair=pair)` or
`BackgroundServer(pair=pair)`, whose `page_url` is that of the pair's page. A
server takes a session or a pair, not both. With a pair, a request without a
`side` acts on the left picture, so the page of one picture at `/` shows that.

### Who gets in

- The server listens on `127.0.0.1` only.
- A WebSocket needs the token, a new one for every server, as
  `ws://127.0.0.1:PORT/ws?token=...`. The page URL has it in the fragment, which
  a browser does not send. The server logs no address, so no log holds it.
- A WebSocket that states an `Origin` needs the server's own,
  `http://127.0.0.1:PORT` or `http://localhost:PORT`, or an allowed one, which
  is named in full: there is no `*`. A client that states none, which no browser
  is, needs the token only.
- Every HTTP request has to name the server in `Host`: `127.0.0.1`, `localhost`
  or `[::1]` with its port. A page that points a name of its own at this machine
  is refused.
- An image arrives as bytes; the server reads no file a client names.

Anyone who has the token can use the server until it stops.

### Requests over the socket

Each connection has a `RequestHandler` of its own, and a session of its own or
the one the server was [handed](#live-view-of-a-script). It has a pair of its
own too once it sends a [request of a pair](#requests-of-a-pair), apart from that
session, or the one the server was handed.

A request is a text message

```json
{"header": {"op": "detect", "layers": ["mag"], "id": 1}, "buffers": 0}
```

followed by as many binary messages as `buffers` says, at most 8. `header` is
the request's header as described under [Requests](#requests).

The answer is a text message holding the answer's header, followed by one binary
message for each entry of its `arrays`, in their order. No message is
compressed.

The requests of a connection run one after another, in the order they arrive.
So none is answered as `superseded`: a front end that tunes a value sends its
next `detect` once the running one is answered. Requests of different
connections run side by side.

A server with a handed session sends a connection a text message of its own
when something else has changed the session, between answers:

```json
{"changed": 12, "edited": true, "arrays": []}
```

It has no `id`. `changed` is the session's revision, and `edited` says that a
selected line can be kept. The connection whose request made the change is not
told. With a handed pair, the notice of a picture's change names its `side`, and
one with `"pair": true` says that the matches, the calibration or the 3D lines
have changed.

A faulty header is answered with `"status": "error"`. A message that does not
fit the framing closes the connection:

| Close code | Cause |
| --- | --- |
| 1002 | A text that is not `{"header": ..., "buffers": n}` or is longer than 1 MiB, a binary message that was not announced, or a text where a buffer is due. |
| 1009 | A message, or the buffers of one request together, over 128 MiB. |
| 1011 | The server failed on the connection. |
| 1001 | The server stops. Best effort: a client that is still sending or reading may see the connection drop without it. |

## The page

The full single-image workspace keeps the image, right controls and bottom
results panes in place as you switch tabs or enable full Profile. Drag the
divider beside the controls to change their width, or drag the divider below
the image to change the results height. With a divider focused, use Left and
Right or Up and Down for its axis. Home minimizes the adjacent pane and End
maximizes it. The sizes apply to the current view.

The controls and plots scroll inside their panes, with the tab bars still
available. At narrower widths the line table sits above the plots in the
results pane.

What the page shows and does is specified in
[the analyzer viewer spec](../../openspec/specs/analyzer-viewer/spec.md).

![The page: the windmill with its lines, the line table, the profile of the
selected line and the detector's settings](docs/page.jpg)

The page at the server's address is one view on one session:

- **Load** an image with the file button, drop it onto the page, or choose one of
  the [examples](#examples) under `example`; `easy` and `hard` bring their
  ground truth for the tab `Evaluate`. A photo is turned as its EXIF
  orientation says. It is shown fitted; the wheel zooms about
  the pointer and dragging pans.
- **Guides.** A round `?` beside a part opens its guide: how to use it, step by
  step, and what its values mean. It stands beside the part, so that the part can
  be used while reading, and links lead from guide to guide. Escape, **Close** or
  the same button closes it. **Help**, a section that is closed at first, lists
  them all: getting started, the detector, the profile sliders, editing lines,
  the three line tools, the line profile, the quality surface, the gradient
  arrows, comparing and searching, the scores, the inspector, matching two
  pictures and the 3D lines. What holds for both, they share with the help of
  the Qt [Line Analyzer](../../apps/line_analyzer/README.md): the texts in
  [resources/help](../../resources/help/), which are MIT licensed like the rest
  of the package.
- **Tune**, in the tab `Detect`, the preprocessing values, the detector, a
  preset and each of the detector's parameters, whose tooltips say what they do.
  `detector` offers every [detector](#detectors) of the session, the added ones
  too. **Reset parameters** goes back to the detector's own values. `scaling`
  chooses how a scaled image is resampled. `preset` is disabled for a detector
  without presets, and `LsdEL RCMG`
  reports that it needs a color image where the image has no colors. Every change
  detects again, as **Detect** does. One detection runs at a time: what is changed
  meanwhile is detected together, once, with the latest values. A value the core
  refuses is reported, and its control shows the value still in use. While a
  detection runs, the button reads **Detecting...**; one that fails says so in
  place of the line count.
- **Profile**, a section under `preset` that is closed at first, tunes the
  detector with the sliders of [its profile](#profiles): `detail`,
  `gap tolerance`, `min length` and `precision`, 0 to 100, and the `contrast
  factor`, 0.1 to 2, and `noise factor`, 0.5 to 2. **Auto from image** sets them
  to what suits the prepared image, **Reset** back to 50 and 1, and **Apply**
  sets the detector's parameters and detects again; until then no parameter
  changes. While the section is open, the image's contrast, noise, edge density
  and dynamic range are stated below, each from 0 to 1. A detector without a
  profile has the controls disabled.
- **Look** at the image or at one of the detector's layers, chosen under
  `shown`; a layer is drawn in colors from blue, its lowest value, to red, its
  highest, unless [`colors`](#display) chooses another map. The pointer reads
  the pixel's position and value.
- **Arrows** of the gradient are drawn in green over the image and under the
  lines while `arrows` beside `shown` is ticked, with the values `cell`,
  `threshold` and `scaled` of [`gradient_arrows`](#usage). They are those of
  the prepared image: a new image or other preprocessing asks for them again, a
  detection does not. The page starts with `cell` 8, so that they can be read
  with the image fitted, where a session's default is 1. `color` draws them in
  another color. `source` chooses what they show: `gradient`, or with a
  [quadrature detector](#usage) `phase` or `phase + direction`, those of
  [`phase_arrows`](#usage). These are of the last detection and follow every new
  one; with a detector without a phase the page says so.
- [**Display**](#display), a section that is closed at first, chooses how the
  image and the lines are drawn.
- **Inspect** a line: click it in the image or in the table below. It is marked
  in both, and its [profile](#the-profile-of-a-line) is drawn, the mean and
  deviation of the shown image or layer along the line shifted by -5 to 5
  pixels. A new detection drops the selection.
- **Change** the selected line, in the tab `Lines` or in the image, **improve**
  and filter the lines, and **run tools**, as described below.
- **Evaluate** the lines against ground truth, in the tab `Evaluate`, as
  [described below](#evaluating-against-ground-truth).
- **Compare** detectors and **search** for better parameters, in the tab
  `Compare`, as [described below](#comparing-and-searching).

The file button, the status line, errors, the shown layer, the arrows and the
pointer's value stay above the tabs. The arrow keys, Home and End go from tab to tab.

The status line counts the lines and states the time from sending the detection
to drawing its lines. The page needs a browser with WebGL2, and runs in
Chromium, Firefox and WebKit. An image wider or
higher than the graphics card's largest texture is drawn thinned out; its lines
and values are those of the whole image. Once the connection is gone, as after
an upload too large for the server, the page says so and has to be reloaded.

### Display

The choices of the section `Display` change what is drawn and nothing else:
none of them detects, and none is stored. `line graph` asks the session which
lines are connected.

- **Image.** `image`, ticked at first, shows the image or the layer; without it
  the lines, arrows and grid stand on the dark background. `in color` draws the
  image of a color file or array in its colors, with the preprocessing applied;
  it is disabled for an image without colors. A detector reads them or not as
  before. `smooth` blends neighboring pixels where the image is zoomed in,
  where else each pixel is a square of one value.
- **Colors.** `colors` draws the image or the layer through a color map: `auto`,
  the image gray and a layer in `jet`; `gray`; `jet`, blue to red; `hot`, black
  over red and yellow to white; `cold`, black over blue and cyan to white; and
  `hues`, round the circle of hues, for a layer of angles such as `dir`. An
  image drawn `in color` keeps its colors.
- **Lines.** `line color`, orange at first, for lines, normals and marks;
  `lines`, which hides them, and a hidden line cannot be picked or dragged in
  the image; `normals`, each from its line's middle, `normal length` image
  pixels long, 10 at first, from 1 to 99; and `marks`, a square at each line's
  start and an arrowhead at its end. The selected line keeps its own color, and
  the lines of `Show before` their cyan.
- **Grid.** `grid`, off at first, draws lines at round image coordinates over
  the image and under the arrows and lines, 1, 2 or 5 times a power of ten
  image pixels apart and at least 50 screen pixels, so that zooming in makes
  them finer. `grid behind` puts it behind the image, where it reaches over the
  whole view and shows around the image and where `image` is unticked.
- **Line graph.** `line graph`, off at first, draws [which lines are
  connected](#edge-segments-and-the-line-graph): a white square where two pieces
  of one edge meet, a magenta one where edges meet, and magenta strokes to the
  lines that belong to it, with the counts of both below.
- **View.** **Fit image** shows the whole image again, and **Zoom to line**
  brings the selected line into the middle, as large as it fits with a margin
  of 8 image pixels, at most 64 screen pixels per image pixel.

### The profile of a line

Ticking `full` above the profile makes room for all of it, of the shown image or
layer:

- **Values.** `range`, 5 pixels to either side by default, from 1 to 50; `per
  px`, the offsets per pixel, 1, up to 40; `every`, the pixels between two
  samples along the line, 1, at least 0.1; and the interpolation, `bilinear`.
  They apply to the folded profile too, and a value outside its range is set to
  the nearest one inside.
- **Plot.** `deviation`, ticked at first, draws it around the mean. `auto fit`,
  ticked at first, scales the plot across the line to what it draws; unticked,
  the axis stays as it was, to compare lines, until **Fit**.
- **Across** the line: the mean over the offsets, the deviation around it, and
  in red the cross-section, the values at one position.
- **Along** the line: its own values, at offset 0, with the position marked. A
  line with more than 10,000 samples is shown by 10,000, spaced evenly.
- **Position.** The slider under the plots chooses it, as a share of the line's
  length from its first end point, so that it stays when another line is
  selected. Beside the slider is the value of the line there, and a red line
  across the range marks the place in the image.

Unticked, neither the values along the line nor a cross-section are asked for.

### The quality surface

`Surface`, beside `Profile`, draws the [quality surface](#usage) of the selected
line: the mean linear Sobel magnitude of the prepared image along it, over a
grid of shifts and rotations, as filled and meshed cells colored from blue to
red by their height.

- **Values.** `shift (px)` and `rotation`, the range to either side, 1 and 1;
  `samples` on each, 41; `line step`, the pixels between two samples along the
  line, 1, or with `step is a count` the number of them; `fast`; the
  interpolation, `bilinear`; and the `source`, `sobel` or the detector's layer
  `mag`.
- **Drawing.** `plot` draws the surface as `filled mesh`, `filled`, `wireframe`,
  `hidden line` or `points`, or with `no plot` not at all, which leaves the
  axes and the marks, and `axes` as the `frame` of the floor with the
  upright axis, a `box` or `none`. **Shift side** and **Rotation side** look at
  it from the side, along the rotations and along the shifts.
- **Marks.** A white dot is the line as it is, a magenta one the position
  `Optimize position` with the same values would move it to. Both are written
  below, with the least and the largest value of the grid.
- **Turning.** Dragging turns the surface about its upright axis and tilts it,
  from the side to the top; **Reset view** goes back. No turn asks the server
  for anything.

The surface follows the selected line and a move that is not kept yet. It is
asked for only while it is shown, one request at a time, as the profile is not
while the surface is.

### Changing lines

`table columns`, at the top of the tab `Lines`, states for each line of the
table its `ends` (`x1`, `y1`, `x2`, `y2`, length and angle) or its `geometry`
(the distance from the origin along the normal, the normal `nx`, `ny`, the center
`cx`, `cy` and the length).

The tab `Lines` changes the selected line by a shift along its normal, a
rotation and a move of either end, as [a session does](#usage). Each has a
slider, reaching 2 pixels, 5 degrees and 10 pixels either way, and a number
field, which takes larger values. The image, the profile and the surface show
the moved line while the values change; the table keeps the line as it is. **Keep** makes the
move a step and **Reset** drops it. Selecting another line, a flip, a drag or a
tool keeps the move first; **Undo**, a detection or a changed setting drops it.

In the image, the selected line has a handle at each end. Dragging a handle
moves that end, and dragging the line elsewhere moves the whole line; a press
anywhere else pans or selects. A drag is a step once the button is let go.

**Flip normals** and **Flip direction** work on all lines. Below them,
`Optimize position`, `Join broken lines` and `Filter by significance`, the other
[built-in tools](#built-in-tools), each open to their values and a button
**Run**. An added tool whose tab is `lines` is there too. A tool is given the
selected line, which `Optimize position` uses with `selected_only`.

The steps are listed, and **Undo** takes back the last one. **Show before** draws
the lines as they were before the last step in cyan under the current ones, so
that removed and moved lines stand out; it follows every step and undo. A new
detection discards the steps. **Repeat N steps** is there when the session has
[tool steps to repeat](#usage), whose names its tooltip lists, and runs them on
the current lines. It goes then, and is back when what it has done is undone or
after the next detection. A change that keeps the number of lines keeps the
selection.

**Save CSV** saves the current lines as `lines.csv` with the columns
`x1,y1,x2,y2,normal_x,normal_y`, each number with all of its digits. **Python
script** shows [the session's script](#usage), which repeats the detection and
the steps, with a button that copies it. A change of the lines closes it.

### Running tools

The tab `Tools` shows each added [tool](#tools) with its description, a control
for each of its values and a button **Run**. A run is a step like any other; a
value the tool refuses or a failure is reported, and the lines stay. A notebook
adds a tool with `widget.session.add_tool()`; the web
server and the widget add those of [installed
packages](#tools-of-installed-packages). The built-in tools are in the tab
`Lines`.

[What a tool shows](#what-a-tool-shows) is drawn with its controls: a table,
which builds only the rows in view, a plot with its axes and a picture. Marks
are drawn over the image. They stay while the session keeps them, so new lines
take them away, and a run from Python reaches an open view too. More than 5,000
marks are moved with the image while it is panned or zoomed and drawn anew once
it rests.

A tool that [follows the selection](#what-a-tool-shows) is run again after
**Run** whenever the selection or the lines change, with the values it was run
with, until **Stop**. What it refuses, such as that no line is selected, stands
beside its controls.

### Evaluating against ground truth

The tab `Evaluate`, after `Tools`, measures the lines against
[ground truth](#ground-truth). It is wider than the other tabs, and what it
draws over the image is drawn while it is open. While it is closed, nothing is
asked of the server for it.

**Ground truth.** The file button takes a CSV or text file, whose content is
sent; the server opens no path. A file over 32 MiB is refused unsent. A file the page or the library refuses is reported, and the ground truth there was stays. For **normalized coordinates**, tick the box and
set `image_width`, `image_height`, `reduced_scale` and `offset` before choosing
the file. A file of several images waits for one to be chosen under `image`.
The lines of the chosen image are drawn over the image, under the detected
lines, and **Clear** forgets them. The ground truth is the session's: every view
of a notebook widget or of a [live view](#live-view-of-a-script) shows the same,
what Python has loaded included. It cannot be edited.

**Scores.** **Evaluate** states precision, recall, F1, sAP and the counts of
[`evaluate`](#scores) at the `match threshold`, 5 pixels at first, and colors
both kinds of line by the one-to-one pairs of the accuracy measure, as the
legend says: a detected line with a partner green and one without red, in place
of the `line color`; a truth line with a partner blue and a missed one yellow.
Another threshold evaluates again. The scores and colors go as soon as the lines
or the ground truth are others -- after a detection with another result, a
change of a line, a tool or an undo, from this view or another -- and
**Evaluate** gives new ones.

**Ground Truth Inspector.** **Match** matches as
[`match_ground_truth`](#matches) does, with the checks `distance`, `angle` and
`error`; an unticked one is left out. The colors then show these matches, and
the legend states the checks. The truth lines are listed with their end points,
length, angle and number of matches. Choosing one, in the list or by a click in
the image, marks it in a white rim, draws the lines that match it wider and
lists them with their error value, angle difference, length difference and end
distances; a click on such a row selects the line. `highlighted only` draws the
chosen truth line and its lines alone, with the selected line, and a click hits
nothing else. A truth line that was missed has an empty list. While the colors
show the scores, the wider line is the truth line's one partner in them.

**Truth line and line.** With a truth line chosen and a line selected, matched
or not, the values of [`compare_to_truth`](#matches) are stated, the distances
signed. They are of the line as it is, not of a move that is not kept yet. A
click where both lie chooses both, one on a truth line alone keeps the selected
line, and one on nothing unchooses both.

Matches go like the scores when the lines or the ground truth are others.

**Comparison.** With `compare with before a change` ticked, the matches of the
lines as they were are kept when the lines change, and the lines are matched
again with the checks of the controls, at once while the tab is open, else when
it is opened again. Both lists stand one above the other. Where both have as many
matches, `gain %` is the fall of each match's error value against that of the
match in the same row before, in percent of the earlier one, positive where the
error fell; `–` where the earlier error is 0. Where the sizes differ, no
percentage is given. The earlier set is always the one matched last: after
several changes with the tab closed, that is from before the first of them.
Other ground truth drops what was kept, as does unticking.

**Save LaTeX** writes `analysis.txt` with the tables of the application's
inspector: the lines of the matches before, those of the matches after and,
where there are percentages, the errors with them. The captions name the image
of the ground truth, escaped for LaTeX.

### Comparing and searching

- **Detectors** to compare are ticked in a list, at first every detector that is
  not a variant; `All` and `None` tick them. `preset` runs each with that preset
  instead of the values the session holds for it, and `runs, the fastest counts`
  repeats each detection. **Compare** starts, and each result appears when its
  detector is done: lines, time, F1 of whole lines and of covered length, with
  precision and recall in the row's tooltip. Ticking a row draws its lines over
  the image in a color of its own, and **Use** chooses its detector and preset.
- **Parameter search** lists the chosen detector's numbers and switches with
  their default range, `low`, `high` and `step`; ticked ones are searched.
  Ground truth has to be loaded in `Evaluate`. **Search** starts it, the status
  states the best score so far, and the result lists the session's own values
  and the best configurations; **Apply** sets one's values.

**Cancel** ends either after the detection that runs. One of the two runs at a
time, and the image can be tuned meanwhile; results of an image that has changed
say so and their lines are no longer drawn. Ground truth, images and settings are
those the session had when the job started.

### Working on the page

What the page does, and that the shipped script is what the source builds to,
is specified in
[the viewer spec](../../openspec/specs/analyzer-viewer/spec.md).

The page's source is the TypeScript in `web/`, entered at `viewer.ts`: the
page itself there, the elements of the [views](#views-on-their-own) in
`elements.ts`, the panels in `panels.ts`, the tab `Compare` and the line graph
in `compare.ts`, and what they show with in the other modules. The guides are
the Markdown files in `web/guides/`, which the bundle holds as text;
`markdown.ts` draws the part of Markdown they use, and `guides.ts` lists them.
A line `<!-- help:include path -->` in a guide stands for a text of
[resources/help](../../resources/help/), which the Qt Line Analyzer includes the
same way.
A test holds the values and defaults the tools' guides state to the tools. The
committed
`static/viewer.js`, which
the server serves, is what esbuild makes of it, so that neither the server nor a
build of the wheel needs Node. Bazel fetches the esbuild `MODULE.bazel` pins,
for Linux and macOS. From the repository root:

```bash
python3 -m tools.ci.targets run setup-deps    # installs the pinned type checker
python3 -m tools.ci.targets run web           # bundles into static/
python3 -m tools.ci.targets run web-check     # checks types and that static/ is current
python3 -m tools.ci.targets run test-browser  # drives the page in three browsers
```

`static/index.html` is written by hand. `viewer.js` exports
`mount(element, transport, listener)`, which builds the page in a shadow root of
the element, and `webSocketTransport(url)`; any object with a
`request(header, buffers)` that resolves to `{header, buffers}`, in the order of
the calls, is a transport. Its default export is what the widget renders, and
importing it registers the [element](#html-element). See
[the front end's checks](../../docs/development/ci.md#the-front-ends-checks)
for what `test-browser` installs.

## Notebook widget

What the server, the widget, the HTML element and the wheel do is specified in
[the hosts spec](../../openspec/specs/analyzer-hosts/spec.md).

In Jupyter, `AnalyzerWidget` shows [the page](#the-page) in a cell's output,
on a session in the kernel. It needs no server and no network port:

```python
from lsfm_analyzer.widget import AnalyzerWidget

widget = AnalyzerWidget("resources/windmill.jpg")
widget  # the last line of a cell shows it
```

and in later cells:

```python
widget.lines  # the current lines, (n, 6), or None
widget.selected  # the index of the selected line, -1 for none
widget.session.move_line(0, shift=1.0)  # a step on the session
widget.session.run_tool("Flip normals")  # and a tool, see Tools
widget.session.parameters()  # the Session behind the views
widget.session.apply_preset("accurate")  # drops the lines
widget.session.detect()  # the views show the new ones
```

The views follow the session: what Python changes, they show by themselves, once
the running cell has ended. As on a [live view](#live-view-of-a-script), they do
not detect on their own while following. `widget.refresh()` makes them read the
session anew, drop the selection and detect where there are no lines.

`AnalyzerWidget(image=None, *, detector=None, session=None)` takes as image a
file's path, the content of an image file or an 8-bit array, and detects it at
once. Instead of a detector's name it takes a `Session`. The widget adds the
[installed tools](#tools-of-installed-packages) to the session it shows and
changes nothing else of a given one. `selected` is a synced `traitlets` attribute, which can be observed and set;
it is -1 again once the lines are others. It stays through a `move_line`,
`set_line`, `undo` or `run_tool`, from a view or from Python, that keeps the
number of lines.

Every display of a widget is a view on the same session. What one view changes,
the others show at once, without detecting again. Loading, choosing and clearing
[ground truth](#ground-truth) are changes too, through which the others keep
their selection.

A display of a widget that holds an image has a PNG of the prepared image with
its lines beside the view, its longer side at most 1024 pixels. It is of the
moment of the display, and does not follow the view. It is what a reader sees
where widgets cannot be rendered at all, such as on a code hosting site.
JupyterLab, opening a saved notebook without the widget's model, shows its own
error in place of the view instead. After a kernel restart, run the cell again
to get a view that works.

Jupyter takes 10 MiB in one message, so a view sends a larger upload in parts,
up to 128 MiB, as the server takes; load a larger image in Python with
`widget.session.load_image()`. A request is answered when the kernel gets to it, after a
cell that is running.

`widget.close()` closes the views; the session stays.

Under Bazel, depend on `//python/lsfm_analyzer:widget`. The
[example notebook](../../examples/notebooks/demo_web_line_analyzer.ipynb)
goes through all of this.

## HTML element

A page of another application embeds [the page](#the-page) as an element. It
loads the script from a running [server](#web-server), which has to be told the
page's origin, such as with `--allow-origin http://localhost:8000`:

```html
<script type="module" src="http://127.0.0.1:8765/viewer.js"></script>
<lsfm-analyzer url="ws://127.0.0.1:8765/ws?token=TOKEN"></lsfm-analyzer>
```

`TOKEN` is the server's `token`, which the application that starts the server
passes to its page. Whoever has it can use the server until it stops.

The element is 640 pixels high unless the page's styles say otherwise. A new
`url`, set as the attribute or as the property, closes its connection and starts
over with a new session, as removing the element closes it; moving it within the page keeps it. It does not connect
again by itself once a connection is lost.

It tells the page by events, which bubble and leave a shadow root:

| Event | `detail` |
| --- | --- |
| `lsfm-detect` | `{count}`, after each detection that succeeds. |
| `lsfm-select` | `{index, line}` when a line is selected or the selected one is changed, `line` being `[x1, y1, x2, y2, normal_x, normal_y]`; `{index: -1}` when none is any more, by a click, by a new detection or by a change of the number of lines. |

### A page from a public address

A page served by this machine itself, on `127.0.0.1` or `localhost`, loads the
script and connects without more ado. For a page from another address, such as a
public web page, Chromium asks its user for permission to reach this computer
(its "local network access"; the permission is `loopback-network`, formerly
`local-network-access`), and blocks both the script and the socket until it is
granted. The page has to be an `https` page: from a plain `http` one Chromium
asks nothing and blocks. The server has nothing to send for this, but it has to
allow the page's origin with `--allow-origin`.

Where a socket does not open, the page says what holds it back: that the page is
not `https`, that the browser has not been allowed to reach this computer or
blocks it, or else that the server at that address did not let the page in,
with the origin to allow. It never states the token. After the permission is
given, reload the page.

A script that the browser blocks cannot say anything, so a page that takes it
from the server tells its user itself:

```html
<script type="module" src="http://127.0.0.1:8765/viewer.js"
  onerror="document.body.append('Allow this page to reach this computer, and see that the analyzer runs.')"></script>
```

The tests stand in for a public page with Chromium's switches for that (seen in
Chromium 159); it has not been tried from a real public address. Firefox and
Safari were not tried from a public page either.

## Look

The page, the two-pictures page, the single parts, the element and the notebook
widget share one theme, `web/theme.ts`: a neutral surface, one accent for the
main action of a panel, and a dark stage behind images and 3D lines. It has a
light and a dark set of colors, and the system's setting picks one, in a
notebook too, whatever the notebook's own theme is.

![The page in the dark theme](docs/page-dark.jpg)

A page that embeds the analyzer chooses the theme and fits the controls to
itself by setting these custom properties on any ancestor of an element:

| Property | Sets |
| --- | --- |
| `--lsfm-color-scheme` | `light` or `dark`, instead of the system's setting |
| `--lsfm-bg`, `--lsfm-panel`, `--lsfm-sunken` | the backgrounds of views, sidebars and tracks |
| `--lsfm-control`, `--lsfm-hover` | the face of buttons, at rest and under the pointer |
| `--lsfm-border`, `--lsfm-control-border` | separators and the edges of controls |
| `--lsfm-text`, `--lsfm-muted`, `--lsfm-danger` | text, secondary text and errors |
| `--lsfm-accent`, `--lsfm-accent-strong` | the main action, focus rings, checkboxes and sliders |
| `--lsfm-selected` | the selected row of the line table |
| `--lsfm-radius`, `--lsfm-font` | the corners of controls and the font |

A color set this way holds in both themes; `light-dark(...)` gives one per
theme. The canvases keep their own colors: the images, the lines and the plots
do not follow these properties, and the plots' colors read on both themes. The
theme needs a browser with the CSS function `light-dark()`: Chrome or Edge 123,
Firefox 120, Safari 17.5, or newer.

## Views on their own

The parts of [the page](#the-page) can be put one by one into an application's
own page or into a notebook. A view shows the lines, the quality surface or the
profile; a panel is the line table, the detector's settings, the tools or the
evaluation. Two views show a [pair](#two-pictures-matching-and-3d-lines) of
pictures. What they show and share is specified in
[the views spec](../../openspec/specs/analyzer-views/spec.md). The
[example web app](../../examples/web_app/README.md) is a page made of them, and
the
[example notebook](../../examples/notebooks/demo_web_line_analyzer_parts.ipynb)
uses them in cells of its own.

![A page made of the parts: detector and optimizer, lines and table, surface,
profile and ground truth](docs/parts.jpg)

### In a page

```html
<script type="module" src="http://127.0.0.1:8765/viewer.js"></script>
<lsfm-session url="ws://127.0.0.1:8765/ws?token=TOKEN">
  <lsfm-lines></lsfm-lines>
  <lsfm-surface></lsfm-surface>
  <lsfm-profile full></lsfm-profile>
  <lsfm-tools tools="Optimize position"></lsfm-tools>
</lsfm-session>
```

The parts inside one `lsfm-session` share its connection, so one session, and
the selected line: what is clicked in `lsfm-lines` or `lsfm-table` is what
`lsfm-surface` and `lsfm-profile` show and what a tool works on, and the
profile's cross-section is marked in the lines. What `lsfm-evaluation` shows of
the ground truth is drawn in `lsfm-lines`, and a truth line is picked there.
They detect once between them, and on a [live view](#live-view-of-a-script) they
follow a script without detecting on their own. The server has to be told the
page's origin, as for the [HTML element](#html-element).

The detector, tools and evaluation panels and the profile, surface, matches and
3D lines views carry the `?` buttons of their [guides](#the-page); the image view
and the table have none. A page can style or hide them as `::part(guide)`:

```css
lsfm-detector::part(guide) { display: none; }
```

| Element | Shows | Attributes and properties |
| --- | --- | --- |
| `lsfm-session` | nothing of its own | `url`; `load(file)`, `detect()`, `request(header, buffers)`, `select(line)`, `selected`, `lines` |
| `lsfm-lines` | the image or a layer with the lines, which are selected and dragged; an image is dropped on it or chosen | `layer`, `arrows`, `data` |
| `lsfm-surface` | the quality surface of the selected line, turned with the mouse | `data` |
| `lsfm-profile` | [the profile](#the-profile-of-a-line) across the selected line and, in full, along it | `full`, `data` |
| `lsfm-table` | the lines, their ends, length and angle; a row selects its line | `data` |
| `lsfm-detector` | **Detect**, the preprocessing, the detector with its preset, [profile](#profiles) and parameters | |
| `lsfm-tools` | the forms of the [tools](#tools), with **Undo** | `tools` |
| `lsfm-evaluation` | the [ground truth](#ground-truth), the scores and the inspector | |
| `lsfm-matches` | the two pictures of the session's [pair](#in-the-browser) with their matched lines, with matching and editing | |
| `lsfm-lines3d` | the 3D lines of the matches, with the calibration and the export | |

In a `lsfm-session` with `lsfm-matches` or `lsfm-lines3d`, an element above takes
`side="left"` or `side="right"` and then shows or changes that picture of the
pair, sharing its selected line; `load(file, side)` loads a picture into a side.
Without `side`, it works on the session's one picture, which is the pair's left
one only where the server was [handed a pair](#live-view-of-a-script). The
[pair's page](../../python/lsfm_analyzer/static/pair.html) is such a page:

```html
<lsfm-session url="ws://127.0.0.1:8765/ws?token=TOKEN">
  <lsfm-matches></lsfm-matches>
  <lsfm-lines3d></lsfm-lines3d>
  <lsfm-detector side="left"></lsfm-detector>
  <lsfm-detector side="right"></lsfm-detector>
</lsfm-session>
```

`lsfm-tools` shows [what a tool shows](#what-a-tool-shows) under its form:
tables, plots and pictures, and a tool that follows the selection runs again in
the panel. Marks are drawn in `lsfm-lines`.

A change in `lsfm-detector` detects again, and every part of the session shows
the new lines. `tools` names the tools of `lsfm-tools`, separated by commas, in
the order they are shown; without it, all of them are. A name the session has no
tool of is reported in the panel. The panels change a session and so take no
numbers.

`lsfm-session` sends the events `lsfm-detect` and `lsfm-select` as the
[HTML element](#html-element) does. `request` sends one of the
[requests](#requests) and then reads what it has changed; a change that drops
the lines, such as of the detector, is followed by `detect()`.

A view also shows numbers of yours and needs no server then. Set its `data`:

```js
view.data = { image: { pixels, width, height }, lines }; // lsfm-lines
surface.data = { values, shift: 1, rotation: 1 };       // lsfm-surface
profile.data = { offsets, mean, deviation };            // lsfm-profile
table.data = { lines };                                 // lsfm-table
```

`pixels` is a `Uint8Array` of gray values, `lines` six numbers per line (`x1,
y1, x2, y2, normal_x, normal_y`) and `values` a square grid, rows of rotations
and columns of shifts from minus to plus the ranges. `value`, `bestShift`,
`bestRotation` and `bestValue` add the two marks to a surface. A profile has
increasing offsets, one mean and one deviation per offset, and takes values along the line as
`along: { values, step, length }`, `step` pixels apart.

### In a notebook

```python
import ipywidgets
from lsfm_analyzer.views import (
    DetectorPanel, EvaluationView, LineTable, LineView, ProfileView,
    SurfaceView, ToolPanel,
)

lines = LineView(widget.session)  # or any Session with an image
surface = SurfaceView(widget.session, follow=lines)
profile = ProfileView(widget.session, follow=lines, full=True)
ipywidgets.VBox([ipywidgets.HBox([lines, surface]), profile])

ToolPanel(widget.session, tools=["Optimize position"], follow=lines)  # one tool
LineTable(widget.session, follow=lines)
DetectorPanel(widget.session)
EvaluationView(widget.session, follow=lines)  # drawn in the lines

lines.selected = 3  # the surface shows line 3 as well
LineView(image, segments)  # an image and lines of your own, without a session
SurfaceView(session.quality_surface(3, shift=2), shift=2)
mean, deviation = session.profile(3, offsets)
ProfileView(mean, offsets=offsets, deviation=deviation)
LineTable(segments)  # your own lines as a table
```

The views of a pair take a `Pair` instead of a session:

```python
from lsfm_analyzer.views import Lines3DView, MatchesView

matches = MatchesView(pair)  # detects where a picture has no lines
space = Lines3DView(pair, follow=matches)
ipywidgets.VBox([matches, space])
matches.selected, matches.selected_right  # the selected lines, -1 for none
```

`follow` links the selected lines of two views of the same pair. A view takes
`height`, and what it does is in `pair` for the script to read.

A part of a session detects once where the session has an image and no lines,
and follows it as the [notebook widget](#notebook-widget) does. `follow` links
the selected line, the shown layer, the mark of a cross-section and what an
evaluation or a tool draws with those of another part of the same session. An
`EvaluationView` and the marks of a `ToolPanel` reach the lines only where the
lines follow that part or it follows them, and a truth line is chosen in its list; in a page it can also be clicked
in the image. A `LineView` takes `layer`, `arrows` and `height`, a
`ProfileView` `full` and `height`, a `ToolPanel` `tools` and `height`, and the
others `height`; all have `selected`. A `ToolPanel` adds the
[installed tools](#tools-of-installed-packages) to its session, and refuses a
name that is no tool of it.

### A lost graphics context

A browser gives out only so many WebGL contexts, so a page or a notebook with
many line views loses some, and a browser may take one back at any time. A view
that lost its context takes a new one with what it showed once it is in sight or
the pointer enters it. Without the pointer it does so at most every ten seconds,
so that views do not take each other's context in a loop. While it has none, it
says so over its image area instead of staying blank, and says so too where the
browser gives it no context at all.

## Limits

- A scaled image is held to Pillow's pixel limit, an image file to twice that,
  raw pixels to none.
- A parameter value the detector cannot work with is refused. A resolution of
  `LsdHoughP` may fit one image and not another, so its detection can fail.
- An array is taken as it is; only an image file is turned as its EXIF
  orientation says.
- Added noise cannot be seeded.
- The built-in detectors are those of `le_lsd`; the ones of `lsfm-contrib` come
  [with that wheel](#detectors-of-installed-packages).
- The detectors of `lsfm-contrib` keep Python's global lock while they detect, so
  such a detection holds up the server's other connections.
- Gradient arrows are refused where `cell` would cut the image into more than
  ten million blocks, from about 10 megapixels at a cell of 1.
- `line_samples` gives at most ten million values. A profile takes at most ten
  million samples along its line and a hundred million over all offsets.
- The server takes a message of up to 128 MiB, and a widget's view an upload of
  up to 128 MiB, in parts where it is over Jupyter's 10 MiB; load a larger image
  [in Python](#notebook-widget).
- The server is for one person on their own machine: it listens on the loopback
  address alone and has no logins.
- A front end that lost its server does not connect again by itself.
- `th_dir` of `LsdFBW` costs about 20 ms at 2 megapixels, several times what
  `mag` costs.
- The `dir` layer is computed by the display path only where a layer is shown; a
  value read at a pixel and a profile of `dir` compute the whole float
  direction once, about 40 ms at 2 megapixels.

## Speed

At 2 megapixels, the lines and one layer should add at most a fifth to the bare
detection. The benchmark measures it for `mag`, comparing `detect` of the
`le_lsd` detector with a `detect` request on an optimized build:

```bash
bazel run --config=release //python/lsfm_analyzer:benchmark
```

`mag` meets the target with every built-in detector; `LsdEL RCMG` gets the
image with three equal channels. The `dir` layer of `LsdEL`, `LsdEP` and
`LsdHoughP` meets it, on four cores and on one, since its 8 bit image is made
from the gradients without the float direction
([report](../../docs/results/direction-display.md)). The bare detections of the benchmark's image take, on four cores, from
about 50 ms (`LsdES`) to 1.4 s (`LsdEL PCSQ`): the variants with quadrature
filters 0.2 to 0.6 s, those with phase congruency 0.7 to 1.4 s, and `LsdHough`
about 1 s.

The benchmark also times the requests of the gradient arrows and the quality
surface, the first one, which computes the Sobel gradient, and with the gradient
kept, and of the image analysis. At 2 megapixels, on four cores:

| Request | First | Gradient kept | Answer |
| --- | --- | --- | --- |
| `arrows` with the defaults | 88 ms | 84 ms | 13 MB, 830,000 arrows |
| `surface`, 41 samples, a line of 186 px | 7 ms | 1 ms | 13 kB |
| `surface`, 101 samples, the same line | 9 ms | 4 ms | 82 kB |
| `suggest_profile` | 124 ms | 123 ms | no array |

It times an `evaluate` and a `match_ground_truth` request of 10,000 lines
against 1,000 truth lines too, each against the `le_algorithm` calls it is made
of, with the same target of at most a fifth more. On four cores:

| Request | Library calls | Request |
| --- | --- | --- |
| `evaluate` | 319 ms | 313 ms |
| `match_ground_truth` with the defaults | 24 ms | 24 ms |

`evaluate` reads every pair of a line and a truth line five times: for the
partners, the scores and the three thresholds of `sap`.

A comparison and a search run beside the requests, so a `detect` takes as long
while one runs as it takes alone. The benchmark's times of this, on the same
image and four cores, with `LsdEL`:

| What | Time |
| --- | --- |
| `detect`, alone | 67 ms |
| `detect`, while a comparison runs | 69 ms |
| `detect`, while a parameter search runs | 67 ms |
| A comparison of the 10 detectors without variants | 4.2 s |
| A search of 100 configurations | 2.5 s |
| `layer_image` of `edge_segments` | 30 ms |
| `line_graph`, about 80,000 nodes | 590 ms |

The line graph's time is `le_lsd.LineGraphBuilder`'s own; on
`resources/windmill.jpg`, 2,726 lines, it is about 30 ms. It holds the
session's lock, so with `line graph` switched on a click on a large image with
very many lines waits for it. The switch is off at first.

The page's status line states the time from sending a detection to drawing its
lines. What a person waits for is timed by
[`page_timings.py`](../../evaluation/python/tools/page_timings.py), from the
action to the painted answer, with optimized bindings in headless Chromium with
WebGL in software:

```bash
python3 -m tools.ci.targets run "BAZEL_FLAGS=--compilation_mode=opt" bindings-env
PYTHONPATH=python uv run python -m evaluation.python.tools.page_timings
```

The times below are of 2026-12-29 on 4 cores of an Intel Xeon at 2.6 GHz. They
move by half and more between two runs, so only large differences mean
something. The images are `resources/windmill.jpg`, 300 x 448, and the same tiled 4 x 4,
2.2 MP.

A click on **Detect**, with `LsdEL` and a blur of 0.6:

| Image | Lines | Page |
| --- | --- | --- |
| `resources/windmill.jpg` | 2,529 | 49 ms |
| The same, tiled 4 x 4 | 40,509 | 197 ms |

On 2026-12-25, on another machine, the page took 29 and 142 ms here where the Qt
application, built optimized, took about 160 and 7,900 ms. No program repeats the
application's times.

A click on a line of the table to its drawn plot, the median of 20 clicks:

| Image | Lines | Profile | Surface |
| --- | --- | --- | --- |
| `resources/windmill.jpg` | 834 | 22 ms | 26 ms |
| The same, tiled 4 x 4 | 13,359 | 45 ms | 48 ms |

Actions with the default detector, `LsdCC`, on the full page and in the
[example web app](../../examples/web_app/README.md), which shows the same
session in panels and views side by side. Each value is the median of ten runs:

| Action | Lines | Full page | Panels |
| --- | --- | --- | --- |
| A changed `edge_min_pixels`, detected again | 834 | 35 ms | 40 ms |
| `Optimize position` on all lines | 834 | 87 ms | 98 ms |
| **Evaluate** against 100 truth lines | 834 | 30 ms | 31 ms |
| A changed `edge_min_pixels`, detected again | 13,359 | 106 ms | 119 ms |
| `Optimize position` on all lines | 13,359 | 1,024 ms | 1,041 ms |
| **Evaluate** against 100 truth lines | 13,359 | 115 ms | 116 ms |

The changed parameter alternates between 30 and its default, which keeps about a
twentieth of the lines.

[What a tool shows](#what-a-tool-shows) at its largest, from a click on **Run**
to the drawing, the median of three runs with `resources/windmill.jpg`. The tool
itself does next to nothing:

| Result | Page |
| --- | --- |
| A table of 50,000 rows and 4 columns | 50 ms |
| A plot of one line series of 100,000 points | 74 ms |
| A picture of 4096 x 4096 gray values | 410 ms |
| Marks of 100,000 segments | 267 ms |

With those 100,000 segments, panning stays at one frame in 17 ms and draws them
anew, in about 0.2 s, once the view rests.

## Tests

```bash
bazel test //python/lsfm_analyzer:all
python3 -m tools.ci.targets run test-browser   # page, widget and element in a real browser
```

`test-browser` also runs the widget in a JupyterLab of its own
(`tests/test_jupyterlab.py`). Both run in Chromium, Firefox and WebKit, one
after the other; `BROWSERS=chromium` before the target runs one alone. The
tests of a page from a public address run in Chromium alone.
