# Proposal

## Why

`LineGraphMatcher` takes about 0.3 s for a pair of photos with 750 usable segments
each, and up to 0.7 s for 1500. A reconstruction matches every pair of its
views: 60 views are 1770 pairs. Two thirds of the time goes into the test which
candidates of a neighbor fit, a quarter into describing the segments of both images
and finding their neighbors, although nothing of that changes from pair to pair.

## What Changes

- `LineGraphMatcher` and `LineGraphDescriptor` do the same calculation with less
  work: slow library calls only where their exact result counts, the
  neighbors' geometry once per segment instead of once per candidate, and no
  mispredicted branches in the innermost loop. The rows of both images are shared
  between threads.
- `LineGraphMatcher::prepare()` returns a `View`: everything the matcher needs to
  know of one image. `match(view, view)` matches two of them. An image in many pairs
  is prepared once.
- `le_lfd` gains `LineGraphMatcher.prepare`, `match_views` and `LineGraphView`.
- `//libs/lfd:bench_line_graph` measures one match, with and without prepared views.

Non-goals: other matches, scores or settings, a GPU version, fewer pairs in a
reconstruction, and a faster appearance descriptor.

## Question

Can matching be at least twice as fast on one thread without changing its result?
Yes when, on HPatches pairs, every match and its distance are the same as before
and the mean time per pair at most half.

## Impact

- Code: `libs/lfd/include/lfd/`, `libs/lfd/tests/`, `libs/lfd/benchmarks/`,
  `libs/lfd/python/`, `libs/lfd/BUILD.bazel`.
- No new dependency. Existing calls keep working and return the same.
- Documents made stale: `libs/lfd/README.md`, `libs/lfd/python/README.md`,
  `docs/BAZEL.md`, `README.md`, `evaluation/python/reports/line_graph_report.md` (the
  time per pair).
- Lister terms: `LineGraphMatcher`, `line_graph_benchmark`, `bench_edge`, `test_le_lfd`

## Decisions

- The result stays the same, not only as good. That can be checked pair by pair, and
  the published scores stay valid without downloading the photo sets again. So nothing is
  dropped that could count, such as candidates with a small score.
- A quick test may only leave out what the exact one would reject too: it has a
  margin for rounding, and what is near the limit goes through the exact test.
- Threads come from `cv::parallel_for_`, as elsewhere in the library. Each block of rows
  writes its own part, so the number of threads does not change the result. Inside a
  caller's own `cv::parallel_for_` over pairs, OpenCV runs the inner loops in one thread.
- A `View` owns copies. References to the caller's segments and graph would be
  a little smaller, but could dangle, most easily from Python.
- A `View` remembers its settings, and a matcher with others rejects it, because it
  would silently match with the wrong neighbors.
- Profile balanced: an intricate inner loop with threads, behind an unchanged result.
