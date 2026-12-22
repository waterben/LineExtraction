# Review

## 2026-12-22 -- openspec-verify -- be1f598 -- no CRITICAL, 8 WARNING, 2 SUGGESTION

Mode `first`: no earlier pass. Base `origin/cuda` (7654492), schema `poc`, no spec deltas, so no scenario to prove. Recommended for verify: opus (`claude-opus-5-5`, effort medium); this turn runs `claude-opus-5-6`.

- **WARNING** `decisions.md`: six decisions are `open`, for `openspec-walkthrough`; `openspec-archive` refuses while one stands:
  - D-001, the accuracy limits
  - D-002, merged as private code
  - D-003, what the prototype contains
  - D-004, the linking on diagonals
  - D-005, the match radii of 10 and 5 pixels
  - D-006, a Sobel kernel of at most 5 taps
- **WARNING** `decisions.md:5`: the reason for D-001 says `LsdCC` reaches a pooled F1 of 0.065 and 0.171 at 10 pixels. D-005 (`decisions.md:21`) and the measurements say those are the values at 5 pixels, and 0.085 and 0.219 the ones at 10. Correct it before a person decides D-001; the limits hold at both radii.
- **WARNING** `tasks.md:39`: the branch adds four files outside every task's `Change:` line: `chain_types.hpp`, `device_line_chains.hpp`, `chain_edges.hpp` and `index_steps.cuh`. The outcome of 3.1 names them with the reason. That is a cause for `make check`, which this pass did not run, as asked; it is left to the proof before the pull request.
- **SUGGESTION** `libs/gpu/tests/test_line_chains.cpp:538`: a kernel of 7 taps, `min_pixels` 1 and `error_distance` 0 are refused by the CPU path too, but only a test that skips without a device checks them. A case on `detect_line_chains` would run in every CI job.
- **SUGGESTION** `proposal.md:56`: the code list of the Impact section lacks the same four files.

Checks:

- Tasks: 6 of 6 ticked, no `Deferred:` line, no repeated evidence.
- `openspec validate gpu-line-detector-prototype --strict`, `task-format-check`, `adr-check`, the log's format, `git diff --check` and `codespell` on the changed files pass.
- `bazel test -c opt` with the CUDA flags on `//libs/gpu:test_line_chains` passes at this commit, from Bazel's cache; its device cases skip here.
- The code follows the proposal's Decisions and ADR 0100. The question's three conditions hold on the recorded numbers.
- Documents: the four the proposal names as stale are updated. The unchanged ones the lister names were checked at the lines that name the detectors or `libs/gpu`, and none describes an old behavior.

Not run here: `make check`, the evaluation on York Urban, and anything on a GPU. The device results are those recorded for oxygen at 4e8fd46; f641ce2 changed `line_rules.hpp` and the test after them. Known open steps: the Windows run, and a second run on oxygen at the final commit.

Afterwards: the reason for D-001 and the list in the Impact section are corrected, the case for the CPU path is added, and the Windows run passed, 15 of 15 targets.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 03e11f1.. -- WP-001 The parallel detector's rules, as a reference on the CPU

- **fix (low)** `libs/gpu/src/line_rules.hpp`: the comment promised equal rounding on every host, while a host compiler may fuse a multiply and an add where the target has it. Fixed: the comment names the condition.
- **fix (low)** `libs/gpu/include/gpu/detail/line_chains.hpp`: `link_chains` did not say that corners are removed and short or weak chains dropped. Fixed.
- **fix (low)** the same header: the throw for another kernel size was not documented. Fixed.
- **fix (trivial)** missing direct includes in the header and the test. Fixed.
- Not a finding, taken up: no hand-built case cut a cycle inside a run of corners. One does now.

No `decide` finding. Checked and found right: the links do not depend on the order of the pixels, two pixels never claim each other, the points that stay touch each other, no overflow up to 32767 pixels a side, no read outside the maps, the split against `LsdCC::splitSeg` and the fit against `EigenFit`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- a2da894.. -- WP-002 Its accuracy against `LsdCC`, measured before any kernel exists

- **fix** `libs/gpu/src/line_chains.cpp`: the reference had been widened to a Sobel kernel of 7 taps, whose products overflow in the suppression. Fixed: 3 or 5 taps again, and the comparison runs both detectors with 5 on the two images concerned (D-006); the adaptive rows are measured again.
- **fix** `evaluation/performance/README.md`: one cause was given for segments without a counterpart, which the table contradicts. Fixed.
- **fix** the same section: "find the drawn segments slightly better" was wrong, since the recall is lower. Fixed.
- **fix (minor)** the same section: the gap search was given by its upper limit. Fixed: 2 or 3 pixels, as the profile sets on these images; the matching is described.

No `decide` finding. Checked and found right: the matching, the pooling, the option names, using one detector twice, the arithmetic of the table.

## 2026-12-22 -- fresh-context reviewer (task loop) -- d0bffd2.. -- WP-003 The same detector as CUDA kernels

- **fix (low)** `libs/gpu/include/gpu/detail/device_line_chains.hpp`: OpenCV reports a failed copy and exhausted memory as a `cv::Exception`, which the comment did not say. Fixed.
- **fix (low)** `libs/gpu/README.md`: the ranking takes log2 of all edge pixels in passes, not of the chain. Fixed, in the proposal too.
- **fix (low)** `libs/gpu/src/line_chains_cuda.cpp`: the size of the packed result could overflow an `int` near the largest image. Fixed: computed in 64 bit and refused.
- **fix (low)** `libs/gpu/src/chain_kernel.cu`: locals named `near` and `far`, which Windows headers define as macros. Fixed.

No `decide` finding. Checked and found right: races, blocks returned to the pool, uninitialized memory, integer ranges, the equality with the reference by reading, a build without CUDA. Still open then: a run on a GPU, and the build with MSVC.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 08ec3e4.. -- WP-004 The timings and the design they support

All five in `docs/adr/0100-link-edge-pixels-in-parallel.md`:

- **fix** `LsdCP`'s patterns were described as single runs, so the claim that `LsdCC`'s split finds the same points did not hold. Fixed.
- **fix** `LsdCP`'s merge mode and its flags were missing. Fixed.
- **fix** `SwitchedEdgeSource` serves neither `LsdCC` nor `LsdCP` today. Fixed.
- **fix (low)** the search that depends on the last step, which both detectors have and the prototype does not, was missing. Fixed.
- **fix (low)** the lines are compared within a tolerance, not exactly. Fixed.

No `decide` finding. Checked and found right: what the program times, the table against the raw output, the other statements about the code, the figures in the backlog.
