# Line Graph Report

**Date:** 2026-12-22

How well does `LineGraph` (see [libs/lsd](../../../libs/lsd/README.md)) do on
photos and on rendered scenes? The first part scores its junctions, the second
the matching of two graphs by `LineGraphMatcher` (see
[libs/lfd](../../../libs/lfd/README.md)).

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
  The annotations are moved to that convention first, by half a pixel on
  Wireframe and by one pixel on York Urban. The strongest gradients across the
  annotated lines lie that far from them.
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
| Wireframe | 462 | 227.7 | 65.9 | 14.0 | 48.5 | 16.0 | 55.3 | 1.0 | 3.4 | 2.5 | 8.7 |
| York Urban | 102 | 525.7 | 77.4 | 8.1 | 55.2 | 8.9 | 60.5 | 0.8 | 5.4 | 1.9 | 13.1 |
| Rendered church | 24 | 183.8 | 11.7 | 5.8 | 91.1 | 5.9 | 92.2 | 0.1 | 2.1 | 0.3 | 4.6 |

For stricter use on photos, only the junctions whose second-longest segment has
at least a given length:

| Dataset | Second-longest segment | Found/img | P 3 px | R 3 px | P 5 px | R 5 px |
|---|---|---|---|---|---|---|
| Wireframe | >= 0 px | 227.7 | 14.0 | 48.5 | 16.0 | 55.3 |
| Wireframe | >= 20 px | 37.1 | 40.2 | 22.6 | 44.8 | 25.2 |
| Wireframe | >= 50 px | 6.1 | 63.5 | 5.9 | 69.5 | 6.5 |
| York Urban | >= 0 px | 525.7 | 8.1 | 55.2 | 8.9 | 60.5 |
| York Urban | >= 20 px | 80.6 | 20.6 | 21.4 | 22.2 | 23.1 |
| York Urban | >= 50 px | 10.4 | 33.5 | 4.5 | 35.7 | 4.8 |

### Reading

- **About half of the annotated junctions are found:** 48.5 % on Wireframe and
  55.2 % on York Urban within 3 px. This is far above chance (3 % and 5 %). The
  other half is missed.
- **Most found junctions are not annotated.** There are 3.5 to 7 times as many
  found as annotated junctions. Annotations mark only the lines people found
  important, so the precision is a lower bound. How many of the other junctions
  are real was not measured.
- **Long branches are more precise.** Asking for two segments of at least 20 px
  raises the precision at 3 px from 14 % to 40 % on Wireframe and from 8 % to
  21 % on York Urban. The price is recall, which falls from 48.5 % to 22.6 % and
  from 55.2 % to 21.4 %. At 50 px only a few junctions per image are left.
- **The rendered scene** shows that 91 % of its visible corners are found. Its
  precision says little: the textures of the walls and roofs draw many small
  corners of their own, which are not in the list. Precision on rendered
  shapes without texture is given in
  [libs/lsd](../../../libs/lsd/README.md#3-line-graph).
- No published figure uses the same junctions, so these numbers are not
  compared with other methods.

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
| Rendered church | 102: views 10, 20 and 30 degrees apart, all around it | Both lie on the same 3D line of the scene |

Photos are scaled down to 800 px on the longer side. The rendered views have 800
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
13 other HPatches sequences.

### How to reproduce

```bash
./tools/scripts/setup_hpatches.sh
bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 4
```

### Results

HPatches, by target image (a higher number is a larger change of view):

| Method | AP | best F1 | top 30 | AP 2 | AP 3 | AP 4 | AP 5 | AP 6 |
|---|---|---|---|---|---|---|---|---|
| LBD | 0.373 | 0.475 | 0.876 | 0.549 | 0.368 | 0.363 | 0.293 | 0.289 |
| LBD + surroundings | 0.495 | 0.590 | 0.909 | 0.712 | 0.498 | 0.511 | 0.388 | 0.364 |
| Graph matching, LBD only | 0.599 | 0.686 | 0.964 | 0.780 | 0.626 | 0.620 | 0.510 | 0.459 |
| Graph matching | 0.632 | 0.703 | 0.951 | 0.811 | 0.656 | 0.679 | 0.541 | 0.470 |

Rendered views, by the angle between them in degrees:

| Method | AP | best F1 | AP 10 | AP 20 | AP 30 |
|---|---|---|---|---|---|
| LBD | 0.459 | 0.588 | 0.689 | 0.441 | 0.234 |
| LBD + surroundings | 0.730 | 0.803 | 0.948 | 0.728 | 0.501 |
| Graph matching, LBD only | 0.856 | 0.904 | 0.953 | 0.853 | 0.756 |
| Graph matching | 0.841 | 0.880 | 0.951 | 0.857 | 0.707 |

| Set | Segments of at least 15 px per image | With a counterpart |
|---|---|---|
| HPatches | 750 | 365 |
| Rendered church | 13 | 8 |

The rendered views have too few segments for a top 30. Matching two HPatches
graphs took 0.4 s per pair, on four cores that ran four pairs at a time.

Of 18.5 matched junctions per HPatches pair, 15.3 lie within 4 px of their true
place.

### Reading

- **Graph matching beats LBD alone** on both sets and at every level: the
  average precision rises from 0.37 to 0.63 on the photos and from 0.46 to 0.84
  on the rendered views.
- **The support of the neighbors is the larger part of the gain.** On the photos
  it alone reaches 0.60, the descriptor alone 0.50. On the rendered views it is
  0.86 and 0.73.
- **Both together are not always better.** The descriptor helps on the photos
  (0.60 to 0.63), but makes their 30 best matches slightly worse, and it costs a
  little on the rendered views at 30 degrees.
- **Depth does not break the method** at these angles, although it expects
  neighbors to move alike. This rests on one scene with about 13 segments in a
  view, though. HPatches scenes are flat, which favors the method.
- **Matched junctions are few but mostly right** (83 %). They need two matched
  segments that meet in both images.
- Real photos of scenes with depth were not measured.
