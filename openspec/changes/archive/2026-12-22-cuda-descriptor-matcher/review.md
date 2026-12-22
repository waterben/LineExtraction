# Review

## 2026-12-22 -- openspec-verify -- f853fdb -- no CRITICAL, no warning, no open decision

Mode `final`: two earlier passes, the last at 0cae775. Base `origin/cuda` at
138e49e, merged into the branch since. Run by the session that made the change,
not by a fresh reviewer. Nothing blocks the archive.

**CRITICAL**: none. **WARNING**: none.

**Settled since 0cae775**

- `expect_no_match` compares the text `there is no pair of descriptors to
  compare`, so the scenario without a pair has a test that can fail.
- The long line of `specs/gpu-matcher/spec.md` is wrapped.
- The matcher's device cases fail where `LSFM_REQUIRE_CUDA_DEVICE` is set and no
  device is usable, checked here without a GPU: 3 fail, 21 pass.

**SUGGESTION** (carried)

- `libs/gpu/README.md`: link `openspec/specs/gpu-matcher/spec.md`, which the
  archive creates.
- `openspec/specs/gpu-backend-policy/spec.md:14` and `:91` say "pixel count",
  where `match.*` passes pairs.

**Checks**

- `openspec validate --strict`, `task-format-check`, `decisions open` (none),
  `bazel test //libs/gpu:all` (8 of 8), `format-check-cpp`, `lint-spell` and
  clang-tidy on the changed test pass.
- The document lister ran in full. The documents it names as unchanged name the
  changed paths without describing the changed behavior.
- Left to CI: the gate and the CUDA compile on the merged branch. The device
  cases run by hand on the GTX 1060 before the merge.

## 2026-12-22 -- openspec-verify -- 0cae775 -- no CRITICAL, 1 warning, no open decision

Mode `delta`: one earlier pass, at 5345ea3. Base `origin/cuda` at cb76126, which
the branch contains. Nothing blocks the archive.

**CRITICAL**: none.

**WARNING**

- `libs/gpu/tests/test_switched_matcher.cpp:115`: the new scenario "There is no
  pair to compare" (`specs/gpu-matcher/spec.md:26`) promises "a reason of its
  own", but `expect_no_match` asserts only that the reason is not empty. By
  reading, without the `pairs == 0` branch of `libs/gpu/src/matcher.cpp:215` a
  build without CUDA would still report the CPU, with `this build has no CUDA
  matcher`, and both cases would pass. No test names the text `there is no pair
  of descriptors to compare`. The code is right; the assertion should compare
  the text (`openspec-apply`, as a new task).

**SUGGESTION**

- `specs/gpu-matcher/spec.md:11`: the edited sentence left one line of 122
  characters in a file wrapped at 80. Rewrap it.
- Carried forward from the pass at 5345ea3, their files unchanged since:
  - `openspec/specs/gpu-backend-policy/spec.md:14` (and `:91`) says "pixel
    count" where `match.*` passes pairs. D-001, which accepts that reuse, is
    settled, so only the wording is left.
  - No workflow runs the `DevicePath` cases
    (`libs/gpu/tests/test_switched_matcher.cpp:533-603`); the file changed, the
    finding stands. `libs/gpu/README.md:107` is wrong for the same reason that
    the gradient's device case "runs on the GPU runners".
  - `libs/gpu/README.md:111-159` has no link to the matcher's spec; add it once
    the archive has created `openspec/specs/gpu-matcher/spec.md`.

**Settled since 5345ea3**

- D-001 to D-004 are `accepted`; the log is well formed, with none `open`,
  `parked` or `defaulted`.
- The spec states the exception for a call with no pair to compare, as the code
  does.
- The reason of mode `auto` says "the size <n>", and its test follows. No other
  file quotes the old text.
- The proposal's Impact list names `libs/lfd/BUILD.bazel` and the performance
  README, and no longer names `MODULE.bazel.lock`.
- The files outside the tasks' `Change:` lines, `libs/gpu/src/backend.cpp` now
  among them, were a cause for `make check`. CI's `gate` job ran it and passed
  on 1bbb25a.

**Checked**

- Tasks: 6 of 6 ticked, no `Deferred:` line; every requirement is on a `Covers:`
  line. The device evidence is still the GTX 1060 run at b2bd5b1; since then the
  library changed only in the wording of a reason.
- Documents: the lister ran in full against `origin/cuda`. The unchanged
  documents it names are still accurate, apart from the suggestions above.
- Ran and passed: `openspec validate --strict`, `task-format-check`,
  `decisions check`, `bazel test //libs/gpu/...` (9 of 9, cached),
  `format-check-cpp`, `lint-spell`.
- CI on 1bbb25a (pull request 72): `gate`, `cpp` and the CUDA `build` passed.
  0cae775 is not pushed; it changes only `decisions.md`.
- Not run by this pass: `make check`, whole-tree clang-tidy and `doc-check-cpp`,
  as asked. Run by nothing so far: the sanitizers and coverage, which need the
  `ci:full` label, and the device cases in any CI run.

Next: `/opsx:archive cuda-descriptor-matcher`, after the warning if it is to be
fixed on this branch.

## 2026-12-22 -- openspec-verify -- 5345ea3 -- no CRITICAL, 6 warnings (4 of them the open decisions)

Mode `first`: no earlier pass. Base `origin/cuda` at cb76126, which the branch
contains. Not ready to archive while D-001 to D-004 are open.

**CRITICAL**: none.

**WARNING**

- `decisions.md:3` D-001, `decisions.md:7` D-002, `decisions.md:11` D-003 and
  `decisions.md:15` D-004 are `open`: `openspec-archive` refuses until
  `openspec-walkthrough` has settled them. New evidence for D-001: on the
  GTX 1060 the GPU wins from 2500 pairs or fewer, and without a calibration
  `auto` leaves 1000 x 1000 on the CPU, 155 ms against 1.38 ms
  (`evaluation/performance/README.md:223`, `:243`).
- `specs/gpu-matcher/spec.md:5`: the requirement says every call asks
  `choose_backend` and runs where it says, and its exceptions leave out a call
  with no pair to compare. `libs/gpu/src/matcher.cpp:215` runs that on the CPU
  without asking, as `gpu/matcher.hpp:43` documents and
  `CpuPath.AnEmptySetGivesNoMatch` asserts in mode `cuda`. The code is
  sensible; the spec needs the exception (`openspec-update`).
- The branch touches files on no task's `Change:` line: `libs/lfd/BUILD.bazel`
  (D-004), `libs/gpu/include/gpu/backend.hpp`, `calibration.hpp` and
  `detail/match_graph.hpp`, `libs/gpu/src/calibration.cpp`,
  `libs/gpu/apps/gpu_calibrate.cpp`, `docs/internal/backlog.md` and
  `evaluation/performance/`. That is a cause for `make check`, which this pass
  did not run, as asked; it is left to CI.

**SUGGESTION**

- `libs/gpu/src/backend.cpp:121` (and the "reach" branch above it): the reason
  a user reads says "40 pixels are below the min_pixels 100" for descriptor
  pairs, and `libs/gpu/tests/test_switched_matcher.cpp:261` pins it. A neutral
  word, or the unit, would avoid the confusion.
- `openspec/specs/gpu-backend-policy/spec.md:14` describes work by its "pixel
  count" and a calibration's samples likewise; both now hold pairs for
  `match.*`. The rule still holds, so nothing is wrong, but the spec could say
  "size". Settle it with D-001.
- `libs/gpu/tests/test_switched_matcher.cpp:533-603`: no workflow runs the
  `DevicePath` cases. `cuda.yml` compiles only and `cuda-gpu.yml` runs
  `//evaluation/performance:test_cuda` alone, so the recorded GTX 1060 run is
  their only evidence and a later regression would go unseen. For the same
  reason `libs/gpu/README.md:107`, older than this change, is wrong that the
  gradient's device case "runs on the GPU runners".
- `libs/gpu/README.md:111-159` states the matcher's tolerances without a link
  to its spec, where the gradient's section has one. Add the link once the
  archive has created `openspec/specs/gpu-matcher/spec.md`.
- `proposal.md:55-58` and `:70`: the Impact list omits `libs/lfd/BUILD.bazel`,
  names `MODULE.bazel.lock`, which did not change, and says
  `evaluation/performance/README.md` stays as it is, which gained a section.

**Checked**

- Tasks: 6 of 6 ticked, no `Deferred:` line, no `defaulted` decision.
- Coverage: every requirement is on a `Covers:` line and every scenario has a
  named test. The device scenarios rest on the run recorded in tasks 2.2 and
  3.2 (GTX 1060: 24 of 24 matcher cases, none skipped).
- Coherence: the code follows the proposal's Decisions. The unchanged documents
  the lister names are still accurate apart from the suggestions above; the
  performance README's tables agree with the committed calibration file and
  with task 3.2. The overlay's digest in `source.json` matches the file.
- Ran and passed: `openspec validate --strict`, `task-format-check`,
  `proposals-check`, `adr-check`, `architecture-check`, `skill-refs-check`,
  `project-check`, `hollow-tests-check`, `py-test-exit-check`,
  `cpp-roots-check`, `lint-spell`. For the `lib_lfd` split:
  `bazel test //libs/gpu/... //libs/lfd/...` (12 of 12, cached) and
  `bazel build //examples/lfd/... //evaluation/performance/...`, consumers
  `core-build` does not reach.
- Left to CI: `make check`, whole-tree clang-tidy and `doc-check-cpp`
  included; the CUDA compile (`cuda.yml`); Windows.
- Run by nothing so far: the sanitizers and coverage, whose workflows need the
  `ci:full` label on a pull request, and the device cases in any CI run.

Next: `/opsx:walkthrough cuda-descriptor-matcher` -- four decisions are open.

## 2026-12-22 -- fresh-context reviewer (task loop) -- b2bd5b1.. -- WP-004 Python

The returned arrays own their data, equal the graph's entries in value and order,
and the inputs are shared for the call alone. Four findings, all `fix`, all fixed:

- An empty mask matched every row, because the C++ matcher reads an empty mask
  as none. A given mask must have one entry per row now, 0 rows included.
- The stub refused a NumPy mask, and a float mask raised `TypeError`. A mask is
  anything NumPy turns into truth values.
- The README sent a gradients-only calibration to `LSFM_CALIBRATION`, which
  replaces the file with the matching crossover rather than adding to it. It
  says so and names the command that measures both.
- The assertion on `reason` held before any match; it compares the text now.

Found by the implementation: `test_le_gpu.py` had no main block, so Bazel
reported it as passed without running a case. It runs all of them now. The check
meant to catch this reads `py_test` rules only, not the `project_pybind_tests`
macro, which is recorded in the backlog.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 3680fd5.. -- WP-003 Calibration and benchmark

The timing, the option parsing, the written file and the stub cases were read
and hold. Three findings, all `fix`, all fixed:

- The documented calibration commands built without `-c opt`, where the CPU
  paths are several times slower and the crossover comes out too low. Both
  commands carry the flag and the README says why.
- The timers and `bench_matcher` looked at the backend only after the loop, so
  a pass that fell back to the CPU in the middle counted as GPU time. Every
  timed pass is checked now, for the gradient too.
- Nothing said that a run measures gradients and matching and replaces the
  whole file, so a custom `--sizes` alone resets the matching sweep. The README
  and the comment of `run_calibrate_command` say it.

Also changed: the message for two samples of one size no longer says "pixels".

## 2026-12-21 -- fresh-context reviewer (task loop) -- 5f5c6b5.. -- WP-002 The GPU path

The OpenCV calls, both result layouts, the exceptions and the fields of the
graph were read against OpenCV's sources and `FmBruteForce` and are correct for
finite distances. Two findings, both `fix`, both fixed:

- A pair at a distance that is not a finite `float` came back from the device as
  "none" and was dropped, so a NaN descriptor (LBD of a flat region) had no
  match on the device and `k` on the CPU. Such a call now runs on the CPU with a
  reason of its own and keeps the device state.
- No device case used one matcher twice. `OneMatcherFollowsChangingSizes` does,
  across both result layouts.

Noted for the calibration: device time grows with `k` times the pairs for `k`
other than 2, while the policy sees the pairs alone.

## 2026-12-21 -- fresh-context reviewer (task loop) -- 82cda25.. -- WP-001 The CPU path of the switched matcher

The matching logic is clean: the results, the input checks and the state after an
exception match `FmBruteForce` and the spec. Two findings:

- `decide`: `lib_gpu` on `lib_lfd` made `le_gpu.so` and `lsfm_gpu_calibrate`
  load the system's ARPACK, LAPACK and BLAS (`readelf -d`), so the wheel's
  `le_gpu` would not import without them. Decided as D-004: the matcher's
  headers are a target of their own, `lib_lfd_matching`; `le_gpu.so` needs only
  the C and C++ runtime again.
- `fix`: the comments of `Workload::pixels` and `BackendPolicy` in
  `gpu/backend.hpp` spoke of pixels only, while matching passes descriptor
  pairs. Fixed.
