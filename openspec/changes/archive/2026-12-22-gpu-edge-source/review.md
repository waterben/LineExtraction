# Review

## 2026-12-22 -- openspec-verify -- 723f393 -- no CRITICAL, 2 WARNING, 5 SUGGESTION

Mode `first`: no earlier pass. Base: `origin/cuda` at 94464fb, fetched; the branch
is not behind it. Recommended for verify: opus (claude-opus-5-5, effort medium);
this turn runs claude-opus-5-6. No Bazel command ran in this pass.

- WARNING, `tasks.md:18`: 1.2 is ticked, but `core-build`, which its `Validate:`
  names and the overlay asks for when `libs/gpu/BUILD.bazel` changes, was not run;
  the `Outcome:` leaves it to CI. Run `python3 -m tools.ci.targets run core-build`
  and record the result, or name it in the pull request's body as left to CI.
- WARNING, `tasks.md:13`, `:18`, `:23` and `:35`: the change resolves to
  `testing: tdd` and `refine.md` says that tdd stands, but every `Outcome:` says
  `test-after`, with no reason, red step or perturbation. The GPU run showed what
  that costs: one case had checked nothing. Add `testing: test-after` to
  `.openspec.yaml`, or record the deviation and its reason in `decisions.md`, with
  `openspec-update`.
- SUGGESTION, `libs/edge/include/edge/nms.hpp:482` and the same loops of `FastNMS4`,
  older than this change: with an `nms_border` of 0, or one wider than
  half the image, the CPU suppression reads outside the image, and that is where
  the switched source sends such an image. The test file knows this
  (`ABorderTheDeviceCannotUseIsNamed`), the backlog does not. Add an item to
  `docs/internal/backlog.md`.
- SUGGESTION, `proposal.md:77`: it says the GPU frequency filters are in an open
  pull request, but they are merged into `cuda` and this branch now. Correct the
  line.
- SUGGESTION, D-001 is `defaulted`: the class is `SwitchedEdgeSource`, not
  `GpuEdgeSource`. Open to review with `openspec-walkthrough`.
- SUGGESTION, D-002 is `defaulted`: a derivative whose response can exceed 27 145
  runs on the CPU, and `lib_edge`'s suppression stays as it is. Open to review
  with `openspec-walkthrough`.
- SUGGESTION, D-003 is `defaulted`: nothing is calibrated for the edge source yet,
  so mode `auto` uses `min_pixels`. Open to review with `openspec-walkthrough`.

What was checked:

1. Completeness: all 4 tasks are ticked; no `Deferred:` line.
2. Correctness: every requirement is on a `Covers:` line, and every scenario has a
   test. The host cases passed at 60cf5a5's code, and the device cases of 546c2df on
   a GTX 1060 on Windows and Linux, as the caller reports. Not proven yet, and
   reported as pending rather than as findings: the device cases as 60cf5a5 changed
   them, with the new `EqualsTheCpuSourceWhileTheKernelChanges` and
   `EqualsTheCpuSourceForAGaussian`, on a GPU, and the UBSan run of
   `test_switched_edge_source`. Their results belong in the `Outcome:` of 1.2 and
   2.1.
3. Coherence: the code follows the proposal's Decisions. The lister ran against
   `origin/cuda` with the proposal's terms; the unchanged documents it lists were
   searched for what this change touches, and none describes the old behavior.
   `libs/gpu/README.md` links to `openspec/specs/gpu-edge-source/spec.md`, which
   exists once the change is archived.
4. The branch: read in full against `FastNMS8`, `FastNMS4` and
   `NonMaximaSuppression`. The kernel's comparisons, direction codes, thresholds
   and border are the CPU's; 27 145 is the bound of the `int` products; the
   README's Gaussian example holds by calculation (26 010 at scale 49, 55 080 at
   100). The filters and the CPU reasons moved out of `SwitchedGradient` unchanged.
   No core target reaches a contrib one. No defect found.
5. The decision log: well-formed, nothing open or parked.
6. The checks: `openspec validate gpu-edge-source --strict` and
   `task-format-check` pass. The caller's recorded runs were accepted, not
   repeated. Left to CI: `core-build` and the rest of the gate.

## 2026-12-22 -- fresh-context reviewer (task loop) -- e5f557e..546c2df -- WP-001 and WP-002

No defect in the product code; five `fix` findings, all fixed, none needs a
person. The run on a GTX 1060 failed at the first one as well.

- `fix`, high: the case for the kernel's reach used 5 taps on a 3-pixel-wide
  image with an empty cause, so it checked nothing without a device and failed
  with one. It uses 7 taps now and expects the reason.
- `fix`, medium: every device case set the policy per image, which drops the
  device state, so no two images shared it. The policy is set once per source
  now; `EqualsTheCpuSourceWhileTheKernelChanges` switches 3, 5 and 3 taps, and
  `EqualsTheCpuSourceForAGaussian` adds the Gaussian.
- `fix`, medium: the Sobel 7 case ran the CPU suppression on a full-contrast
  image, where its `int` products overflow. The image is dark enough now.
- `fix`, low: `policy` and the lazy getters can throw `cv::Exception` when the
  device fails during a download; the header did not say so.
- `fix`, low: `device_support.cpp` and `device_derivatives.cpp` were missing from
  the task's `Change:` line and the proposal's Impact.

Found while fixing: a Gaussian of 7 taps at `grad_scale` 100 can respond with
55 080 and stays on the CPU; the README says so.
