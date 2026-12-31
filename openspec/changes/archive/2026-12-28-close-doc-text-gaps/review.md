## 2026-12-28 -- openspec-verify -- 38c915d6c41ab050543b366088f3959dfcea8464 -- no CRITICAL, no WARNING, no SUGGESTION

Mode `delta`: one earlier pass, on 7a7aff6. Checked the seven files 38c915d changes,
every task and the affected documents. Base `origin/main` c651288, fetched again.

The earlier findings, each checked again and dropped:

- WARNING, line endings: `examples/lsd/src/lsd.cpp` and `libs/lsd/include/lsd/lsd_fbw.hpp`
  have CRLF on every line again. Against `origin/main` only the intended edits are left.
- SUGGESTION, stereo link: `python/lsfm/README.md` links to `docs/concepts/stereo-lines.md`,
  which exists and covers what the link says.
- SUGGESTION, backlog: the item asks for several views (`MultiviewStereo`) only.
- SUGGESTION, hierarchy: `libs/lfd/README.md` says that it shows the matchers and filters
  for lines. The tree has all of those the headers define.
- SUGGESTION, comment: `python/lsfm/data.py` no longer speaks of two build systems.

Completeness: all eleven tasks are ticked, with no `Deferred:` line. Coherence: the lister
against `origin/main` shows 33 unchanged documents. They were searched for the changed
names and claims, and those nearest to the change were read, not all 33 in full; none
found describes the old behavior. Every document of the Impact list is changed. No
`decisions.md`.

Rerun on this commit, passing: `openspec validate --strict`, `task-format-check`,
`docs-pages-check`. Accepted as reported for this content, not rerun: `bazel test` of
`//libs/lsd:all` and `//python/lsfm:all` (15 of 15), the build of `//examples/lsd`, `lint`,
`format-check-py`, `format-check-cpp`. Since the first pass, code files changed in line
endings and one comment only, so its other results stand. Left to CI: the full
`make check`, with what the first pass names.

## 2026-12-28 -- openspec-verify -- 7a7aff6961e63dd7712a7704c8613c80d4e96110 -- no CRITICAL, 1 WARNING, 4 SUGGESTION

Mode `first`: no earlier pass, everything checked. Base `origin/main` c651288.

- WARNING: `examples/lsd/src/lsd.cpp` and `libs/lsd/include/lsd/lsd_fbw.hpp` were
  converted from CRLF to LF by 7e23171. `git diff --ignore-space-at-eol` leaves one
  to three changed lines in each; the plain diff rewrites all 142 and 583 lines, hides
  the edits and moves the blame. 141 other tracked files keep CRLF, so it is no
  repository-wide cleanup. Restore the CRLF endings and keep the edits.
- SUGGESTION: `python/lsfm/README.md:148` describes the stereo reconstruction without
  a link to `docs/concepts/stereo-lines.md`, which the merge brought in and which
  has its method, limits and measured result. Link it.
- SUGGESTION: `docs/internal/backlog.md:66` still asks for a concept page "3D line
  reconstruction". The merged `docs/concepts/stereo-lines.md` covers it for two
  pictures. Narrow the item to several views, or remove it.
- SUGGESTION: `libs/lfd/README.md:252` presents its hierarchy as what the headers
  define, but leaves out the point matchers and filters (`StereoPointMatcher`,
  `MotionPointMatcher`, `StereoPointFilter`, `MotionPointFilter`). Add them, or say
  that the tree shows the line classes.
- SUGGESTION: `python/lsfm/data.py:658` still says "both build systems" in a comment,
  the wording this change removes from the main README. Say Bazel alone.

Completeness: all eleven tasks are ticked, with an `Outcome:` and no `Deferred:` line.
Correctness: no spec deltas; the one named test exists and passes. Coherence: the
branch follows the proposal's decisions. The documents the lister shows unchanged
were searched for the changed names and claims, not each read in full; none of the
matches describes the old behavior. The merge resolution keeps both sides of
`libs/geometry/README.md`, and the paragraph on `parse_middlebury_calibration`
matches the function. No `decisions.md`.

Rerun on this commit, all passing: `openspec validate --strict`, `task-format-check`,
`docs-pages-check`, `proposals-check`, `lint`, `format-check-cpp`, `format-check-py`,
`format-check-notebooks`, `typecheck-py`; `bazel test` of `libs/geometry`, `libs/lsd`,
`libs/lfd`, `libs/imgproc/python`, `python/lsfm` and `python/lsfm/synthetic`, 61 of 61;
the build of `examples/lsd`; the notebook `demo_whats_new.ipynb`; the five Python
examples of `python/lsfm/README.md`, the contour and color gradient examples, and the
`MultiviewStereo` example through its Python binding.

Not rerun: the C++ README examples, whose recorded results are accepted, and
`tutorial_2_pipelines.ipynb`, where one heading changed. The branch touches files
outside the tasks' `Change:` lines, which is a cause for `make check`; the focused
checks above cover those files instead, since the edits are comments, docstrings and
documentation. Left to CI: the full `make check`, with `typecheck-cpp`, the full
`doc-check-cpp`, the contract tests of `test` and the remaining Bazel targets.

Resolved after the pass: the warning (CRLF endings restored) and the four suggestions.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 1e2537e.. -- WP-004 Show what is new in notebooks

1. Medium, fix: the README says `ColorSobelGradient.process` releases the
   interpreter lock and no test covered it. Fixed: added to the parameters of
   `test_gradient_process_lets_other_threads_run`.
2. Low, fix: the notebook stated the noise behavior of three detectors as general.
   Fixed: "On this image".
3. Low, fix: `libs/imgproc/python/README.md` called `magnitude()` int32. Fixed: float32.
4. Low, fix: the same README listed `ndarray_converter.hpp`, which does not exist.
   Fixed: line removed.
5. To confirm in the output: the claims of the notebook about the other detectors.
   Confirmed by running it, but `LsdFBW` loses F1 with the orientation test alone.
   Fixed: the sentence names that test.
6. Optional: the `SobelGradient` docstring listed kernel sizes 1 to 7. Fixed: odd, 3 to 31.
7. Backlog: non-finite LBD values for segments without gradient, and two statements
   of `docs/development/notebooks.md`. Added to `docs/internal/backlog.md`.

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
