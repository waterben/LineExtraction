## 2026-12-28 -- fresh-context reviewer (task loop) -- 7e23171.. -- WP-003 Document the Python package lsfm

Three `fix` findings in `python/lsfm/README.md` and no `decide` finding. All are
fixed in this commit.

1. It did not say that the default triangulation needs a rectified pair.
2. It did not say that `TestImages` does not find the BSDS500 Bazel downloads.
3. It did not say that `split` is needed for BSDS500 in subdirectories.

Also corrected, outside the task's `Change:` list: three docstring statements in
`python/lsfm/reconstruction.py` that contradicted the new README. The code
defects the implementer and the reviewer found are on the backlog.

## 2026-12-28 -- fresh-context reviewer (task loop) -- cc804a8.. -- WP-002 Describe the classes and detectors that had no description

`fix` findings and no `decide` finding. All are fixed in this commit, or put on
the backlog where the reviewer said so.

1. `libs/lsd/README.md` said the precise sub-pixel flags refine the points; with
   the default estimator they change nothing.
2. `libs/lsd/README.md` called every threshold a share of the largest gradient
   magnitude; only the two NMS thresholds are.
3. `libs/lsd/README.md` called `th_dir` the gradient direction; it is the edge
   direction.
4. Wrong statements near what this work package documents, in files outside the
   tasks' `Change:` lists: the `fit_line_segments` docstring example returned
   nothing; the multiview docstrings promised an empty result for every
   degenerate case; `lsd_fbw.hpp`'s brief was cut off; the LSD example and its
   README misdescribed `LsdCP` and named a class that does not exist;
   `libs/geometry/README.md` built a segment in a way that does not compile.
5. Backlog: the 3D names in `libs/geometry/python/README.md` and the precise
   sub-pixel flags.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 6a2963e.. -- WP-001 Correct what the documentation says wrongly

Five `fix` findings, no `decide` finding. All are fixed in this commit.

1. `libs/lfd/README.md` said every line matcher takes options by name; two do
   not. It now names the classes that do.
2. `libs/lfd/README.md`'s class hierarchy named classes that do not exist.
3. `libs/lsd/README.md`'s Burns example called `gradientThreshold`, which
   `LsdBurns` does not have.
4. `libs/lsd/tests/test_lsd_implementations.cpp` still expanded the name as
   "Fast Gioi". The file is outside the task's `Change:` list and is changed for
   this comment alone.
5. The NFA value of `LsdFGioi` was described as the number of false alarms; it is
   minus its decimal logarithm.
