# Line Graph Report

**Date:** 2026-12-22

How well does `LineGraph` (see [libs/lsd](../../../libs/lsd/README.md)) do on
photos and on rendered scenes?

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

- **About half of the annotated junctions are found:** 48 % on Wireframe and
  55 % on York Urban within 3 px. This is far above chance (3 % and 5 %). The
  other half is missed.
- **Most found junctions are not annotated.** There are 3.5 to 7 times as many
  found as annotated junctions. Annotations mark only the lines people found
  important, so the precision is a lower bound. How many of the other junctions
  are real was not measured.
- **Long branches are more precise.** Asking for two segments of at least 20 px
  raises the precision at 3 px from 14 % to 40 % on Wireframe and from 8 % to
  21 % on York Urban. The price is recall, which falls from 48 % to 23 % and
  from 55 % to 21 %. At 50 px only a few junctions per image are left.
- **The rendered scene** shows that 91 % of its visible corners are found. Its
  precision says little: the textures of the walls and roofs draw many small
  corners of their own, which are not in the list. Precision on rendered
  shapes without texture is given in
  [libs/lsd](../../../libs/lsd/README.md#3-line-graph).
- No published figure uses the same junctions, so these numbers are not
  compared with other methods.
