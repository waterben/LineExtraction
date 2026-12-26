# Review

## 2026-12-26 -- openspec-verify -- 8a760e2 -- 0 CRITICAL, 0 WARNING, 0 SUGGESTION

Mode `delta`: checked what changed since 8068b6b. This pass ran in the session that made the fixes, not in a fresh context.

- The four findings of the pass on 8068b6b are settled: D-001 is `accepted`, the finished item left the backlog, the four headers include `<string>`, and the paragraph on threads is wrapped.
- All tasks are ticked, and `decisions open` names no entry. The delta changes no behavior a document describes; the unchanged documents the lister names only link to the changed ones.
- `openspec validate --strict`, `task-format-check`, `lint-spell` and `format-check-cpp`: passed.
- `bazel test //libs/lsd/...`: 12 of 12 passed. `//libs/edge/...`, `//libs/lfd/...`, `//libs/eval/...` and `//python/...` build with the changed headers. clang-tidy on `lsd_binding.cpp`: no finding.
- Left to CI: the full `check` on this commit, clang-tidy on the other sources included.

## 2026-12-26 -- openspec-verify -- 8068b6b -- 0 CRITICAL, 2 WARNING, 2 SUGGESTION

Mode `first`: no earlier pass, so everything was checked, the whole branch from its merge base with `origin/main` included. Recommended for verify: opus (claude-opus-5-5, effort medium); this turn ran claude-opus-5-6.

- WARNING, `openspec/changes/bind-analyzer-basics/decisions.md:3`: D-001, the removed task on detectors written in Python, is `open`. `openspec-archive` refuses until `openspec-walkthrough` has settled it.
- WARNING, `docs/internal/backlog.md:37`: the item "Bindings for the first version" is still listed as open work, although this branch delivers it. The backlog's own rule removes an item in the change that executes it.
- SUGGESTION, `libs/lsd/include/lsd/lsd_el.hpp:234`, `lsd_ep.hpp:240`, `lsd_hcv.hpp:200` and `ld_base.hpp:120`: these headers name `std::string` without including `<string>`; it arrives through other headers. `lsd_ld.hpp` includes it.
- SUGGESTION, `libs/lsd/python/README.md:90`: one line of the section on threads was not wrapped again after an edit.

What was checked:

- Completeness: all 13 tasks are ticked, and no `Deferred:` line is left.
- Correctness: the change has no spec deltas. The test each task names exists and passes, and each of the proposal's five criteria has a passing test or a recorded measurement.
- Coherence: the code follows the proposal's Decisions. The four documents the Impact list names as stale are updated, and no unchanged document the lister names describes the old behavior.
- Whole branch: no further finding. The release of the global lock is safe with the image conversion, which takes the lock again before it frees an array.
- `openspec validate bind-analyzer-basics --strict` and `task-format-check`: passed.
- `check`, run in full because the branch also touches `docs/internal/backlog.md` and `libs/lsd/README.md`, which no `Change:` line names: ran through its last step without a failure; pytest 1429 passed and 13 skipped, Bazel 109 of 109 tests passed (from the cache), clang-tidy 137 files without a finding.
- `bazel test --config=tsan //libs/lsd:test_lsd_threads`, because later tasks changed the headers it covers: passed.
- A script on a 1.25 MP image, not kept: eight Python threads, each with its own detectors, found the lines one thread found, for all seven detectors; every layer passed through `line_profile`; no reference to the image was left over.
- `bazel test` with `--config=asan` and with `--config=ubsan` on `//libs/lsd:all //libs/edge:test_segment_map`: 11 of 11 passed in each.
- Not run: the coverage floors, which a pull request checks only with the label `ci:full`. No sanitizer covers the binding code itself.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 2843531bf46440512acd5627715786c6467268d8.. -- WP-004 Sample the profile of a line

- `fix`, medium, `libs/geometry/python/src/geometry_binding.cpp`: a segment without a direction gave the value of pixel (0, 0) at every offset. It gives NaN now. `Mean` has the same gap, which is on the backlog.
- `fix`, low to medium, same file: the check for a step that is too small assumed a normal of length 1, so another segment could still overflow the sample count. It takes the length of the normal into account now, and its limit is ten million samples, because a step just above the old limit could take gigabytes.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 63442a14a9a92a54fe8636cf6e6367cedac32f93.. -- WP-003 Hand over lines and maps as arrays

- `fix`, low, `libs/lsd/python/README.md`: the section on the maps did not say that the layer `segment_map` of `LsdCC` and `LsdCP` labels its pixels otherwise, nor that `LsdEP.pattern_map()` covers edges without a segment. Both are stated now.
- `fix`, low, `libs/lsd/README.md`: the interface of `LdBase` did not list the named `imageData`, which a detector may override now. Added.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 962e4592d2d627bc499b04202055ea91fd85b113.. -- WP-002 Describe parameters

- `fix`, low, `libs/lsd/python/src/lsd_binding.cpp`: the text of `edge_pattern_tolerance` gave the change that starts a new pattern, but a change of that size still fits the current one. Reworded.
- `fix`, low, `docs/internal/backlog.md`: the item on `FBW_PATAN` repeated the header, which contradicts the code. It is an item of its own now and says that both disagree.

## 2026-12-26 -- fresh-context reviewer (task loop) -- c414d9f4d19cd88f3ec352bd91208cb3ac743513.. -- WP-001 Detect without blocking Python

- `fix`, low, `libs/lsd/python/README.md`: the section on threads said that the next `detect` overwrites earlier results. The returned segments, lines and layers point into the detector's memory, so an old list can also point to freed memory. The README now says to finish with them, or to copy the numbers, before the next `detect`.
