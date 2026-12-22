# Review

## 2026-12-22 -- openspec-verify -- 360b587 -- no CRITICAL, no WARNING, 1 SUGGESTION

Mode `delta`: one earlier pass, at 86df889. Recommended for verify: opus
(claude-opus-5-5, effort medium); this turn runs claude-opus-5-6.

Verdict: ready to archive.

1. SUGGESTION, branch, carried forward: `origin/main` is still ahead by one merge
   and touches `libs/lsd/include/lsd/lsd_cc_base.hpp` and
   `docs/internal/backlog.md` too. The merge has no conflict, and the tests of
   `libs/lsd` and `libs/edge` passed on a trial merge with 582b54b.

The earlier findings:

- D-001 is `accepted`, by the person's own answer.
- The whole gate passed in CI at eb5a15c, the doc comment check over every header
  included. Only `decisions.md` changed since.
- Task 2.1 names the comment in `test_filter_binding.cpp`, the proposal says what
  a floating-point magnitude changes, and the wrapping step of a crossing is on
  the backlog.

What was checked:

- The delta changes no code: the backlog, the change's own files and
  `tools/cpp/api-docs-baseline.txt`, whose line for `zc_base` was outdated.
  `docs-cpp` failed on it before and passes now.
- All 7 tasks are ticked, with no `Deferred:` line; the log blocks nothing.
- `openspec validate --strict` and `make task-format-check` pass.
  `bazel test //libs/edge/... //libs/imgproc/... //libs/lsd/...`: 42 of 42, from
  Bazel's cache at this content.
- Documents: the lister names 13 unchanged ones. `docs/BAZEL.md` and
  `docs/development/api-docs.md`, new for the baseline, describe the file and not
  its lines, and stay accurate, as do the others.

## 2026-12-22 -- openspec-verify -- 86df889 -- no CRITICAL, 2 WARNING, 4 SUGGESTION

Mode `first`: no earlier pass. Recommended for verify: opus (claude-opus-5-5,
effort medium); this turn runs claude-opus-5-6.

Verdict: the tasks are done and proven, and the code follows the Decisions. Not
ready to archive while D-001 is open.

1. WARNING, decision log: D-001 (2.3, a pixel on a saturated diagonal that ties
   with its lower neighbor counts as the maximum) is `open`. A person has to
   review it with `openspec-walkthrough`; `openspec-archive` refuses until then.
2. WARNING, checks: the branch touches two paths outside its tasks' `Change:`
   lines, `tools/cpp/doc-comments-baseline.txt` and
   `libs/imgproc/python/tests/test_filter_binding.cpp`, which is a cause for
   `make check`. It was not run here and is left to CI's gate, with the doc
   comment check over every header, which task 1.2 records as not completed.
   Pending CI is not a pass.
3. SUGGESTION, `tasks.md` 2.1: no `Outcome:` names the comment changed in
   `test_filter_binding.cpp`; only the commit message does.
4. SUGGESTION, `proposal.md`, What Changes: "Results change only where a response
   exceeds 27145" holds for integer magnitudes. With a floating-point one,
   `FastNMS4` and the detectors no longer truncate the 22.5 degree line, so a
   pixel almost on that line can change its direction at any response; the
   Decisions say so. The line analyzer uses `FastNMS4` with floating-point
   types.
5. SUGGESTION, `libs/edge/include/edge/zc.hpp:219`, older than the change: the
   step of a crossing is cut to the Laplacian type, so with `short` a step beyond
   32767 wraps around and the crossing can fall below the threshold. Found by
   reading, not by a test. No code in the repository runs a zero crossing on a
   `short` Laplacian of that range; a backlog item would do.
6. SUGGESTION, branch: `origin/main` is 7 commits ahead and changes
   `libs/lsd/include/lsd/lsd_cc_base.hpp` and `docs/internal/backlog.md` too. A
   trial merge has no conflict, but the merged code was not built or tested.

What was checked:

- Tasks: all 7 ticked, no `Deferred:` line. The change is on `poc` and has no spec
  deltas; every test a `Test:` line names exists and passes.
- `openspec validate --strict`, `make task-format-check` and the format of
  `decisions.md` pass.
- Rerun because later tasks changed their files (1.1, 1.2, 2.1):
  `bazel test //libs/edge/... //libs/imgproc/... //libs/lsd/...`, 42 of 42 pass, all
  from Bazel's cache at this content; `//libs/edge:test_zc` with AddressSanitizer
  over the test sources passes. The failures on the old headers and the benchmarks
  are taken from the tasks' records.
- `bazel build //... --keep_going` succeeds with no failed target. It leaves out
  what needs Qt5, the line analyzer included, without saying so; the same build
  with `--//tools/bazel/features:qt5=true --//tools/bazel/features:opengl=true`
  compiles those too and succeeds.
- Documents: the lister names 12 unchanged ones. Those of `libs/edge`,
  `libs/imgproc` and `libs/lsd`, their consumers' and the process documents stay
  accurate; `docs/internal/backlog.md` is updated as the Impact list says.
- Branch: no other copy of the 22.5 degree comparison is left in `libs/`, `apps/`,
  `evaluation/` or `examples/`; no new dependency, no path of a hard stop.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 5387991.. -- WP-002 Compute gradients and suppressions without overflow

1. `fix` (low): the detector test said that a step of 64 gray values fits into
   `short`; it saturates at all eight angles, so no case held the 64-bit
   comparison alone. Fixed: a step of 50 was added, whose largest response is
   30000, and the comment corrected.
2. `fix` (low): the recorded benchmark did not support "no slower than the
   noise". Fixed: measured again with nine interleaved runs, spread included; the
   medians are equal within it.
3. `fix` (low): two test comments gave `cv::sqrt` as the reason for a `float`
   magnitude. Fixed.
4. `fix` (low): `LsdCC` cut the gradient to `int` before the comparison, so it did
   not compute as `FastNMS8` does for a floating-point gradient. Fixed: it casts
   to the magnitude type. No detector in the repository uses such a gradient.
5. `decide`, outside the promise and older than the change: the image form of
   `AbsoluteMagnitude` returns `CV_16S` whatever its magnitude type is. Left as it
   is, on the backlog.

## 2026-12-22 -- fresh-context reviewer (task loop) -- e40e414.. -- WP-001 Find the zero crossings the Laplacian holds

1. `fix` (low): no assertion covered the bound of 2 below and to the right in
   `zc_base`. With the end border set to the start border every test still passed,
   and only AddressSanitizer would have shown the read past the last row. Fixed:
   `ZCTest.WithoutGradientTheSmallestBorderIsWiderBelowAndRight` fails with that
   change.
2. `fix` (low): the proposal and task 1.2 said that every border that worked
   before gives the results it gave before. At a border of 1 without a gradient
   the second to last row and column are no longer searched. Fixed: both say so.
