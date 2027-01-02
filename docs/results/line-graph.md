---
question: Does the line graph find the junctions of a photo, and does it help to match lines between two views?
answer: It finds about half of the annotated junctions. Matching by it raises the average precision over LBD alone from 0.37 to 0.63 on flat scenes and from 0.25 to 0.48 on scenes with depth, and there to 0.63 with matched points.
measured: 2026-12-29
machine: 4 cores of an Intel Xeon at 2.1 GHz, built with -c opt
data: Wireframe, York Urban, HPatches, ETH3D and a rendered church
program: evaluation/python/tools/line_graph_benchmark.py
---
# Line Graph Report

How well does `LineGraph` (see [libs/lsd](../../libs/lsd/README.md)) do on
photos and on rendered scenes? The first part scores its junctions, the second
the matching of two graphs by `LineGraphMatcher` (see
[libs/lfd](../../libs/lfd/README.md)).

## Junctions

### What is measured

`LsdEL` detects the segments and `LineGraphBuilder` builds their graph, both
with default settings. The positions of the validated junctions, as
`LineGraph::constraints()` exports them, are compared with known junctions.
A found and a known junction match if they are at most 3 or 5 px apart. Each
one matches at most once, closest pair first. Precision is the share of found
junctions with a match, recall the share of known junctions with a match. Both
are summed over all images of a set.

| Set | Images | Known junctions |
|---|---|---|
| Wireframe | 462 | Implied by the annotated segments |
| York Urban | 102 | Implied by the annotated segments |
| Rendered church | 24 | Visible corners of the 3D scene |

- **Annotated segments** imply a junction where end points of two segments are
  at most 2 px apart, or where an end point lies on another segment
  (`lsfm.synthetic.annotated_junctions`).
- **Pixel positions:** the detector puts the center of the first pixel at 0.
  `tools/scripts/convert_ground_truth.py` moves the annotations to that
  convention, by half a pixel on Wireframe and by one pixel on York Urban. The
  strongest gradients across the annotated lines lie that far from them.
- **The rendered scene** is `build_church_scene` of `lsfm.synthetic`, seen from
  24 points on a circle around it, 640 x 480 px, with textured faces and no
  ground. Its known corners are the corners of the 3D parts that nothing hides.
  Places where one part hides an edge of another are not listed.
- **Chance** is the score of as many junctions as were found, placed uniformly
  at random in each image (fixed seed).

### How to reproduce

```bash
./tools/scripts/setup_wireframe.sh
./tools/scripts/setup_york_urban.sh
bazel run //evaluation/python:junction_benchmark -- --jobs 3
```

The photos are downloaded and never committed.

### Results

Precision (P) and recall (R) are in percent.

| Dataset | Images | Found/img | Known/img | P 3 px | R 3 px | P 5 px | R 5 px | random P 3 | random R 3 | random P 5 | random R 5 |
|---|---|---|---|---|---|---|---|---|---|---|---|
| Wireframe | 462 | 229.4 | 65.9 | 13.9 | 48.5 | 15.9 | 55.2 | 1.0 | 3.5 | 2.5 | 8.7 |
| York Urban | 102 | 524.3 | 77.4 | 8.1 | 55.0 | 8.9 | 60.4 | 0.8 | 5.3 | 1.9 | 13.0 |
| Rendered church | 24 | 263.3 | 11.7 | 4.1 | 91.5 | 4.2 | 93.6 | 0.1 | 2.5 | 0.3 | 6.4 |

For stricter use on photos, only the junctions whose second-longest segment has
at least a given length:

| Dataset | Second-longest segment | Found/img | P 3 px | R 3 px | P 5 px | R 5 px |
|---|---|---|---|---|---|---|
| Wireframe | >= 0 px | 229.4 | 13.9 | 48.5 | 15.9 | 55.2 |
| Wireframe | >= 20 px | 37.4 | 40.0 | 22.7 | 44.5 | 25.2 |
| Wireframe | >= 50 px | 6.2 | 63.2 | 5.9 | 69.1 | 6.5 |
| York Urban | >= 0 px | 524.3 | 8.1 | 55.0 | 8.9 | 60.4 |
| York Urban | >= 20 px | 80.5 | 20.5 | 21.4 | 22.2 | 23.1 |
| York Urban | >= 50 px | 10.3 | 33.8 | 4.5 | 36.1 | 4.8 |

### Reading

- **About half of the annotated junctions are found:** 48.5 % on Wireframe and
  55.0 % on York Urban within 3 px. This is far above chance (3 % and 5 %). The
  other half is missed.
- **Most found junctions are not annotated.** There are 3.5 to 7 times as many
  found as annotated junctions. Annotations mark only the lines people found
  important, so the precision is a lower bound. How many of the other junctions
  are real was not measured.
- **Long branches are more precise.** Asking for two segments of at least 20 px
  raises the precision at 3 px from 14 % to 40 % on Wireframe and from 8 % to
  21 % on York Urban. The price is recall, which falls from 48.5 % to 22.7 % and
  from 55.0 % to 21.4 %. At 50 px only a few junctions per image are left.
- **The rendered scene** shows that 91.5 % of its visible corners are found. Its
  precision says little: the textures of the walls and roofs draw many small
  corners of their own, which are not in the list. Precision on rendered
  shapes without texture is given in
  [libs/lsd](../../libs/lsd/README.md#3-line-graph).
- No published figure uses the same junctions, so these numbers are not
  compared with other methods.

### Other detectors

The graph takes the segments, their support points, edge chains and gradient from
the detector, so another detector gives other junctions. Measured on 2027-01-02
with `--config=release`, with the default settings of each detector. York Urban
was not available then.

```bash
bazel run --config=release //evaluation/python:junction_benchmark -- --detector lsdcc
bazel run --config=release //evaluation/python:junction_benchmark -- --detector chains
```

Precision and recall in percent:

| Dataset | Detector | Found/img | P 3 px | R 3 px | P 5 px | R 5 px |
|---|---|---|---|---|---|---|
| Wireframe | `LsdEL` | 229.5 | 13.9 | 48.5 | 15.9 | 55.2 |
| Wireframe | `LsdCC` | 122.6 | 22.7 | 42.1 | 25.6 | 47.6 |
| Wireframe | `LsdChains` | 117.1 | 23.0 | 40.9 | 26.1 | 46.4 |
| Rendered church | `LsdEL` | 263.3 | 4.1 | 91.5 | 4.2 | 93.6 |
| Rendered church | `LsdCC` | 84.5 | 12.1 | 87.5 | 12.3 | 88.6 |
| Rendered church | `LsdChains` | 80.2 | 12.3 | 84.3 | 12.5 | 85.4 |

Wireframe, junctions whose second-longest segment has at least a given length:

| Second-longest segment | Detector | Found/img | P 3 px | R 3 px |
|---|---|---|---|---|
| >= 20 px | `LsdEL` | 37.4 | 40.0 | 22.7 |
| >= 20 px | `LsdCC` | 35.4 | 43.0 | 23.1 |
| >= 20 px | `LsdChains` | 34.6 | 42.6 | 22.4 |
| >= 50 px | `LsdEL` | 6.2 | 63.2 | 5.9 |
| >= 50 px | `LsdCC` | 6.4 | 62.4 | 6.0 |
| >= 50 px | `LsdChains` | 6.0 | 62.9 | 5.7 |

- **`LsdChains`, which runs on a CUDA device, finds fewer junctions than
  `LsdEL`:** 40.9 % of the annotated ones against 48.5 % within 3 px. In turn
  more of what it finds is annotated, 23.0 % against 13.9 %. It stays close to
  `LsdCC`, whose way of linking pixels it follows.
- **The difference is in the short segments.** For junctions of segments of
  20 px or more the three detectors are within a point of recall.

### Short segments

Textured photos give many short segments, and searching them for junctions costs
most of the build. `LineGraphOptions::min_length` leaves segments shorter than it
out of the search. It is 0 by default, which takes every segment. Each segment
keeps its edge either way, so `LineGraphMatcher` matches the same lines; only
junctions change.

```bash
bazel run -c opt //evaluation/python:junction_benchmark -- --min-length 5
bazel run -c opt //evaluation/python:junction_benchmark -- --min-length 8
```

Measured on 2027-01-02, precision and recall in percent:

| Dataset | `min_length` | Found/img | P 3 px | R 3 px | P 5 px | R 5 px |
|---|---|---|---|---|---|---|
| Wireframe | 0 | 229.4 | 13.9 | 48.5 | 15.9 | 55.2 |
| Wireframe | 5 | 220.5 | 14.4 | 48.0 | 16.3 | 54.7 |
| Wireframe | 8 | 160.3 | 17.7 | 43.1 | 20.0 | 48.7 |
| Rendered church | 0 | 263.3 | 4.1 | 91.5 | 4.2 | 93.6 |
| Rendered church | 5 | 244.5 | 4.4 | 91.5 | 4.5 | 93.2 |
| Rendered church | 8 | 101.3 | 10.4 | 90.4 | 10.6 | 91.5 |

- **5 px costs almost nothing:** about half a point of recall.
- **8 px drops real junctions.** On Wireframe the recall falls by 5 points, since
  some annotated junctions join short pieces. Junctions whose second-longest
  segment has 20 px or more stay within 0.5 points.
- So 8 px suits a caller that only uses junctions of long segments, and the
  default keeps all of them.

### Time to build the graph

```bash
bazel run -c opt //evaluation/python:line_graph_benchmark -- --timing
```

The second table times the build on the first two photos of the ten HPatches
sequences, at their full size and with the detector's default thresholds: 21,011
segments per photo on average. One thread, on a virtual machine with four cores
of an Intel Xeon at 2.8 GHz, measured on 2027-01-02:

| `min_length` | Build per image | Junctions per image |
|---|---|---|
| 0, before the faster pair search | 307 ms | 1399 |
| 0 | 163 ms | 1399 |
| 5 | 109 ms | 1334 |
| 8 | 50 ms | 874 |

The faster pair search finds the same pairs, so the graph is the same.

The test of a junction against the gradients and the merging of nodes were made
cheaper after that: a plain square root instead of `std::hypot` for each pixel,
and no distance for nodes that are too far apart in y. The graphs are the same.
On random segments over 800 x 600 px with gradients of noise, one thread, on 4
cores of an Intel Xeon at 2.8 GHz, median of 5 repetitions, measured on
2027-01-02:

| Segments | Before | Now |
|---|---|---|
| 750 | 7.5 ms | 5.5 ms |
| 1500 | 26 ms | 19 ms |
| 6000 | 620 ms | 421 ms |

```bash
bazel run -c opt //libs/lfd:bench_line_graph -- \
  --benchmark_filter=Build --benchmark_repetitions=5
```

## Matching

### What is compared

Do segments match better together with the segments around them than by LBD
alone? Four ways to match get the same segments and the same LBD descriptors:

- **LBD:** pairs that are each other's nearest descriptor, ranked by the ratio
  of the nearest to the second-nearest distance.
- **LBD + surroundings:** the same, with the distance of `LineGraphDescriptor`
  added to that of LBD.
- **Graph matching, LBD only:** `LineGraphMatcher` without that descriptor.
- **Graph matching:** `LineGraphMatcher` with its default settings.

`LsdEL` detects the segments in both images, with the edge thresholds 0.05 and
0.12 instead of the lower defaults 0.004 and 0.012. Only segments of at least 15 px take part. LBD
has 9 bands of 7 px, and every segment runs in the direction of its contrast.

| Set | Pairs | Which segments show the same line |
|---|---|---|
| HPatches | 50: ten sequences of buildings, images 2 to 6 against image 1 | Same direction within 8 degrees, ends within 4 px, 30 % overlap, after mapping by the known homography |
| ETH3D | 118 of eight scenes with depth: up to five per scene for each of 0 to 10, 10 to 20 and 20 to 30 degrees between the views | As on HPatches, after mapping by the measured depth and the known poses |
| Rendered church | 102: views 10, 20 and 30 degrees apart, all around it | Both lie on the same 3D line of the scene |

Photos are scaled down to 800 px on the longer side.

**ETH3D** ([Schöps et al., CVPR 2017](https://www.eth3d.net/)) has photos of
buildings, rooms and outdoor places, with poses and the depth from a laser
scanner. The scenes are the training scenes that show buildings, rooms or
machines: courtyard, delivery area, electro, facade, kicker, office, pipes and
terrace. The angle of a pair is the median angle between the rays of both views to
the points they share. A pair qualifies when at least a fifth of the points of
one view are seen by the other too, and the pairs are spread evenly over all that
qualify. Scenes, pairs and settings were fixed before the first result.

`lsfm.synthetic.transfer_segments` maps a segment: it takes points along it into
space, sees them from the other camera, and keeps the pieces that nothing hides
there. A point on an edge gets the depth of the nearer side. Where neither side
has a depth, as inside large panes and in the sky, the segment is left out of the
score. Where only one side has one, that depth is used. It is right for a roof
against the sky, and wrong for a shiny thing the scanner missed in front of a
wall. Thin things such as cloth or cables can get the depth of what is behind
them. Some right matches therefore count as wrong, for all four methods alike.

The rendered views have 800
x 600 px and show textured faces and the ground, without drawn edges. On them, a
match counts only if the segment of the first image lies on a listed 3D line.
The others come from textures, and their true partner is not known. A listed
line matched to a texture counts as wrong.

- **AP** is the average precision: how high the right matches rank, counting
  the segments that have a counterpart but no right match as 0.
- **Best F1** is the best balance of precision and recall over all cuts of the
  ranked list.
- **Top 30** is the precision of the 30 best matches.

All are means over the image pairs. The settings of the matcher were chosen on
13 other HPatches sequences, and nothing was changed for ETH3D.

Two rules were set for ETH3D before the first result. Graph matching is better
than LBD alone if the mean average precision rises by at least 0.15 and no level
of angle loses. The graph descriptor helps the matcher if it raises the mean
average precision and does so in most scenes.

### How to reproduce

```bash
./tools/scripts/setup_hpatches.sh
./tools/scripts/setup_eth3d.sh --depth \
  --scenes courtyard,delivery_area,electro,facade,kicker,office,pipes,terrace
bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 4
```

ETH3D is licensed under CC BY-NC-SA 4.0, for non-commercial use only. Neither its
data nor files converted from it are in this repository.

### Results

HPatches, by target image (a higher number is a larger change of view):

| Method | AP | best F1 | top 30 | AP 2 | AP 3 | AP 4 | AP 5 | AP 6 |
|---|---|---|---|---|---|---|---|---|
| LBD | 0.368 | 0.468 | 0.873 | 0.545 | 0.357 | 0.361 | 0.287 | 0.289 |
| LBD + surroundings | 0.488 | 0.582 | 0.915 | 0.708 | 0.487 | 0.507 | 0.384 | 0.356 |
| Graph matching, LBD only | 0.593 | 0.679 | 0.968 | 0.776 | 0.617 | 0.611 | 0.502 | 0.458 |
| Graph matching | 0.627 | 0.696 | 0.953 | 0.806 | 0.648 | 0.676 | 0.534 | 0.471 |

ETH3D, by the largest angle between the views in degrees:

| Method | AP | best F1 | top 30 | AP 10 | AP 20 | AP 30 |
|---|---|---|---|---|---|---|
| LBD | 0.250 | 0.369 | 0.605 | 0.372 | 0.204 | 0.169 |
| LBD + surroundings | 0.349 | 0.468 | 0.694 | 0.511 | 0.305 | 0.224 |
| Graph matching, LBD only | 0.477 | 0.584 | 0.758 | 0.653 | 0.435 | 0.336 |
| Graph matching | 0.480 | 0.584 | 0.754 | 0.649 | 0.448 | 0.336 |

ETH3D, average precision by scene:

| Method | courtyard | delivery area | electro | facade | kicker | office | pipes | terrace |
|---|---|---|---|---|---|---|---|---|
| LBD | 0.180 | 0.367 | 0.183 | 0.219 | 0.284 | 0.285 | 0.264 | 0.208 |
| LBD + surroundings | 0.286 | 0.447 | 0.282 | 0.309 | 0.407 | 0.372 | 0.379 | 0.300 |
| Graph matching, LBD only | 0.408 | 0.623 | 0.351 | 0.392 | 0.544 | 0.637 | 0.504 | 0.341 |
| Graph matching | 0.387 | 0.591 | 0.359 | 0.426 | 0.558 | 0.603 | 0.521 | 0.381 |

Rendered views, by the angle between them in degrees:

| Method | AP | best F1 | AP 10 | AP 20 | AP 30 |
|---|---|---|---|---|---|
| LBD | 0.641 | 0.749 | 0.828 | 0.633 | 0.452 |
| LBD + surroundings | 0.762 | 0.836 | 0.953 | 0.757 | 0.564 |
| Graph matching, LBD only | 0.873 | 0.918 | 0.965 | 0.859 | 0.789 |
| Graph matching | 0.869 | 0.906 | 0.964 | 0.872 | 0.764 |

| Set | Segments of at least 15 px per image | With a counterpart |
|---|---|---|
| HPatches | 788 | 391 |
| ETH3D | 483 | 177 |
| Rendered church | 13 | 8 |

The rendered views have too few segments for a top 30.

Time to match two HPatches graphs, mean over the 50 pairs, on a virtual machine with
four cores of an Intel Xeon at 2.1 GHz that runs nothing else:

| Threads | Per pair | Per pair, images prepared before |
|---|---|---|
| 1 | 148 ms | 114 ms |
| 4 | 44 ms | 32 ms |

```bash
bazel run -c opt //evaluation/python:line_graph_benchmark -- --timing
```

The times are of 2026-12-30 and give 20,244 matched segments in all. They vary on
this virtual machine: five runs of one build gave 141 to 167 ms per pair on one
thread and 42 to 44 ms on four. When the matcher was made faster
([106](https://github.com/waterben/LineExtraction/pull/106)), the earlier version
took 272 and 255 ms against 137 and 113 ms and gave the same matches with the same
distances. The scores of the photos above are of 2026-12-29.

Adding the graph descriptor to graph matching changes the average precision like
this:

| Set | Mean change | Pairs it raises |
|---|---|---|
| HPatches | +0.034 | 41 of 50 |
| ETH3D | +0.003 | 66 of 118 |
| Rendered church | -0.004 | 27 of 102 |

Of 18.8 matched junctions per HPatches pair, 15.8 lie within 4 px of their true
place.

### Reading

- **Graph matching beats LBD alone** on all three sets, at every level and in
  every ETH3D scene. The average precision rises from 0.37 to 0.63 on HPatches,
  from 0.25 to 0.48 on ETH3D and from 0.64 to 0.87 on the rendered views.
- **Depth does not break the method,** although it expects neighbors to move
  alike. On photos of scenes with depth it gains 0.23, more than the 0.15 asked for
  and nearly as much as on the flat ones (0.26).
- **Large angles stay hard.** Between 20 and 30 degrees, graph matching reaches 0.34
  on ETH3D, twice the 0.17 of LBD.
- **A reconstruction has to check matches with the poses.** Over all angles, a
  quarter of the 30 best matches per ETH3D pair count as wrong, some of them only
  because of errors in the depth.
- **The support of the neighbors is the larger part of the gain.** Without the
  descriptor it reaches 0.59 on HPatches, 0.48 on ETH3D and 0.87 on the rendered
  views; the descriptor without it 0.49, 0.35 and 0.76.
- **On top of that support, the graph descriptor hardly matters for scenes with
  depth.** It adds 0.03 on flat photos. On ETH3D it adds 0.003 and raises five
  scenes of eight, so by the rule above it helps, but only just. With the earlier
  version of the detection it raised four. On the rendered views it costs a little.
- **The descriptor stays on by default,** since it does not lower the average
  precision on photos. It does make the 30 best matches on HPatches slightly worse
  (0.968 to 0.953). `context_weight = 0` turns it off.
- **Matched junctions are few but mostly right** (84 %). They need two matched
  segments that meet in both images.

## Points from a point matcher

A point matcher can also tell which places the two images show. The matcher takes
such pairs of points as fixed neighbors: a segment pair gains support when a
matched point lies beside both segments at the same place. Such a point does not
depend on the other segments, so it also tells apart places where the segments
around them look alike.

### What is compared

The segments, the descriptors and the pairs are those of
[Matching](#matching), and the score is the same. The added row is graph matching
with its default settings and the points of each image pair. The points came from
[LoMa-B](https://github.com/davnords/LoMa) with the weights trained on
commercially licensed data only (`commercial_loma_B.pt`): a median of 828
matches for an ETH3D pair. Neither the model nor its matches are part of this
repository; `point_matches.py` installs the one and makes the other.

The point settings of the matcher were chosen on the 50 HPatches pairs and then
fixed for ETH3D.

### How to reproduce

Write the photos of all pairs, match them, and pass the matches back.
`--variants` adds the other settings of the matcher:

```bash
./tools/scripts/setup_hpatches.sh
./tools/scripts/setup_eth3d.sh --depth \
  --scenes courtyard,delivery_area,electro,facade,kicker,office,pipes,terrace
bazel run -c opt //evaluation/python:line_graph_benchmark -- --write-photos /tmp/photos
uv run --script evaluation/python/tools/point_matches.py /tmp/photos /tmp/points
bazel run -c opt //evaluation/python:line_graph_benchmark -- \
  --points /tmp/points --variants --jobs 4
```

The other point files and the DISK descriptors, and their rows:

```bash
uv run --script evaluation/python/tools/point_matches.py /tmp/photos /tmp/sift \
  --matcher sift
uv run --script evaluation/python/tools/point_matches.py /tmp/photos /tmp/epipolar \
  --matches /tmp/points --epipolar
uv run --script evaluation/python/tools/disk_descriptors.py /tmp/photos /tmp/disk
for points in sift epipolar; do
  bazel run -c opt //evaluation/python:line_graph_benchmark -- --points /tmp/$points --jobs 4
done
bazel run -c opt //evaluation/python:line_graph_benchmark -- \
  --points /tmp/points --descriptors /tmp/disk --jobs 4
```

LoMa takes about 30 s for a pair on four cores without a GPU. Any other point
matcher can take its place: `--points` reads one `<pair>.npy` per pair, an array (N, 4) of x_a, y_a, x_b, y_b with the center of the first pixel at
0, for the photos `<pair>_a.png` and `<pair>_b.png`.

### Results

HPatches, by target image:

| Method | AP | best F1 | top 30 | AP 2 | AP 3 | AP 4 | AP 5 | AP 6 |
|---|---|---|---|---|---|---|---|---|
| Graph matching | 0.627 | 0.696 | 0.953 | 0.806 | 0.648 | 0.676 | 0.534 | 0.471 |
| Graph matching, points | 0.738 | 0.787 | 0.975 | 0.852 | 0.758 | 0.769 | 0.685 | 0.624 |

ETH3D, by the largest angle between the views in degrees:

| Method | AP | best F1 | top 30 | AP 10 | AP 20 | AP 30 |
|---|---|---|---|---|---|---|
| Graph matching | 0.480 | 0.584 | 0.754 | 0.649 | 0.448 | 0.336 |
| Graph matching, points | 0.630 | 0.706 | 0.846 | 0.755 | 0.604 | 0.526 |

ETH3D, average precision by scene:

| Method | courtyard | delivery area | electro | facade | kicker | office | pipes | terrace |
|---|---|---|---|---|---|---|---|---|
| Graph matching | 0.387 | 0.591 | 0.359 | 0.426 | 0.558 | 0.603 | 0.521 | 0.381 |
| Graph matching, points | 0.574 | 0.712 | 0.504 | 0.653 | 0.684 | 0.702 | 0.627 | 0.571 |

Other choices on ETH3D, each changing one or two things:

| Variant | AP |
|---|---|
| Points only support, they add no candidates | 0.607 |
| Only the nearest point beside a segment (`point_neighbors` 1) | 0.580 |
| `point_weight` 8 instead of 4 | 0.633 |
| `point_temperature` 0.2 instead of 0.4 | 0.598 |
| LoMa matches that fit the epipolar geometry only | 0.628 |
| SIFT matches (OpenCV), a median of 108 for a pair | 0.518 |
| No points, DISK descriptors from beside each segment added to LBD | 0.521 |
| Those DISK descriptors and the points | 0.664 |

The last four rows also depend on settings of their scripts. An epipolar
threshold of 3 instead of 1 pixel gives 0.630. DISK descriptors read 3 or 8
pixels beside a segment instead of 5 give 0.528 and 0.509, and 0.672 and 0.651
with the points. Halving or doubling their weight beside LBD gives 0.505 and
0.530, and 0.651 and 0.654 with the points.

### Reading

- **Points are a large gain for scenes with depth,** where graph matching alone
  is weakest: the average precision rises from 0.48 to 0.63 on ETH3D, in every
  scene and in 109 of the 118 pairs. Between 20 and 30 degrees it rises from 0.34
  to 0.53.
- **They help flat scenes too:** 0.63 to 0.74 on HPatches, where the point
  settings were chosen.
- **The point matcher matters.** SIFT, with a median of 108 matches for a pair,
  gives a quarter of the gain of LoMa.
- **Points and a learned line descriptor add up.** The points give more than the
  descriptor, and both together more than either.
- **Points cost time.** With 750 segments, images prepared before and 1,000
  points, matching a pair takes 47 instead of 31 ms on four threads and 176
  instead of 92 ms on one, in an optimized build on a virtual machine with four
  cores (`bench_line_graph`). The time of the point matcher is not in this.
- **Without points nothing changes:** the matches and their distances are the
  same as before.
