---
summary: A graph of which segments meet, where and how certainly, and matching between two views that uses the segments around each segment.
code:
  - libs/lsd/include/lsd/line_graph.hpp
  - libs/lsd/include/lsd/line_uncertainty.hpp
  - libs/lfd/include/lfd/LineGraphDescriptor.hpp
  - libs/lfd/include/lfd/LineGraphMatcher.hpp
thesis: new
reports:
  - line-graph
---
# Line graph

## Idea

Segments rarely stand alone. They meet at corners, and the windows of a facade lie beside
each other in the same order in every view. The graph keeps this knowledge: where
segments meet gives points a reconstruction can use, and what lies around a segment tells
it from others that look the same.

## How it works

**The graph.** `LineGraphBuilder` takes the segments of any detector. Each becomes one
edge, directed so that its brighter side is on the right. Where segments end or meet
stands a node with a type, such as a corner, a T or a crossing. Its position is a
least-squares fit to the lines that meet, each weighted by how certain it is, and comes
with a covariance.

**Short segments.** A photo with much texture gives many segments of a few pixels. With
`LineGraphOptions::min_length` they keep their edge but join no junction, which makes the
build several times faster and drops the junctions between them
([numbers](../results/line-graph.md#short-segments)).

**The test against chance.** A branch of a junction stays only if enough gradients along
it point across the segment, to the side of its contrast. `LineGraph::constraints()`
exports the junctions that remain, for a reconstruction.

**Matching.** `LineGraphMatcher` keeps several candidates for each segment, those that
look most alike by a descriptor such as [LBD](line-descriptors.md). A candidate then
gains support from every neighbor that has a candidate with the same turn and the same
offset. After some rounds, the pairs that are each other's best are matches.
`LineGraphDescriptor` can add a description of the surroundings to the comparison.

**Points as neighbors.** Matched points of the two images, from any point matcher, can
join as fixed neighbors: a pair gains support from a point that lies at the same place
beside both segments. A point does not depend on the other segments, so it also tells
apart places where the segments around them look alike. This helps most on scenes with
depth, and the matching takes 1.5 to 2 times as long.

How to call it is in the READMEs of [`lsd`](../../libs/lsd/README.md#3-line-graph) and
[`lfd`](../../libs/lfd/README.md#matching-line-graphs).

## Limits

- About half of the annotated junctions of a photo are found. Those with two long
  branches are more often annotated ones, but few.
- Lines that meet in the image may lie at different depths. A T is marked as a possible
  occlusion, and a crossing can be accidental too.
- Matching expects a similar scale and a moderately different view. Between 20 and 30
  degrees it still does twice as well as LBD alone, but finds much less.
- A quarter of the 30 best matches on scenes with depth count as wrong, so check
  them with the poses of the cameras.

## Since the thesis

The thesis names a graph of edge segments as an extension and suggests it for matching,
without building one. The graph, its test against chance and the matcher are new.

## Sources

- The thesis, sections "Graph Extension" (chapter 7) and "Linked Descriptor" (chapter 9).
- The matching follows the idea of relaxation labeling: A. Rosenfeld, R. A. Hummel, S. W.
  Zucker, "Scene Labeling by Relaxation Operations", IEEE Trans. SMC 6(6), 1976.
