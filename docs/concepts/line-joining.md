---
summary: Joins the pieces of a broken line, and tells by its NFA how unlikely a line is by chance.
code:
  - libs/algorithm/include/algorithm/line_continuity.hpp
  - libs/algorithm/include/algorithm/line_merge.hpp
  - libs/algorithm/include/algorithm/line_connect.hpp
  - libs/algorithm/include/algorithm/line_nfa.hpp
thesis: new
reports:
  - line-joining
---
# Joining lines and the NFA filter

## Idea

A detector often returns one straight edge as several segments, and some segments that
noise alone could give. Both can be handled after the detection, for every detector: join
the segments that continue each other, and drop those that are not unlikely enough.

The test against chance follows Desolneux, Moisan and Morel. A segment is meaningful if
an image of noise, searched as widely, would give fewer than one as good. That number is
the number of false alarms (NFA). The library returns `-log10(NFA)`, so higher is more
significant and 0 stands for one false alarm.

## How it works

### Joining

`LineContinuityOptimizer` joins two segments that pass four tests:

| Parameter | Default | Largest value that still joins |
|---|---:|---|
| `max_dist` | 20 px | distance of their closest end points |
| `angle_error` | 5° | difference of their directions |
| `distance_error` | 3 px | distance of the second from the line of the first |
| `parallel_error` | 10 px | gap between them along that line |

It repeats until no two segments pass. The joined segment spans the two farthest of the
four end points, or their averages with `MergeType` `AVG`. Given the gradient magnitude,
it also joins across a longer gap where the mean magnitude along it reaches `threshold`.
A grid over the end points keeps it from comparing lines that are far apart.

`LineMerge` is the older class with the same four tests and no grid. `LineConnect` is
another one: it joins the two segments whose ends are within `max_radius` of each other
with the strongest mean gradient between them.

### The test against chance

- `line_nfa_contrast` judges a segment by the smallest gradient magnitude along it: how
  likely it is that all its pixels reach that value, given the magnitudes of the image.
- `line_nfa_orientation` counts the pixels whose gradient is within `tau` (22.5°) of the
  segment's normal, against the chance `p` (0.125) of each to agree.

Both take all segments at once, as the number of tests depends on them, and return one
value per segment. Keeping the segments of 0 or more keeps the meaningful ones, and
sorting by the value ranks them.

The Line Analyzer has both as the tools "Join broken lines" and "Filter by significance".

## Limits

- Joining cannot tell one broken edge from two edges that lie on one line, such as the
  frames of two windows.
- `distance_error` 3 px also joins the two sides of a narrow bar into one slanted line.
  On photos, 1 px keeps the lines closer to the edges.
- `LineConnect` does not test whether its two segments lie on one line. It joins them at
  a corner too and returns the straight line between their far ends. `max_angle` lets
  through parallel lines that lie beside each other.
- `line_nfa_orientation` counts the gradient's side: a segment whose normal points against
  the gradient gets a low value. Pass it flipped as well and take the larger value.
- A value depends on all the segments of the call, so values of two calls do not compare.

## Since the thesis

The thesis validates edge segments by the NFA and says that the same test can be applied
to line segments afterwards. `line_nfa_contrast` and `line_nfa_orientation` do that for
the segments of any detector. Joining segments is not in the thesis, and the release it
was submitted with joined them in the Qt Line Analyzer only.

## Sources

- A. Desolneux, L. Moisan, J.-M. Morel, "Meaningful alignments", International Journal of
  Computer Vision 40(1), 2000, and "Edge detection by Helmholtz principle", Journal of
  Mathematical Imaging and Vision 14(3), 2001.
