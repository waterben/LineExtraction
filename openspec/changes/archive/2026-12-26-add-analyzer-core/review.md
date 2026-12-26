# Review

## 2026-12-26 -- openspec-verify -- 24bb4ca -- 0 CRITICAL, 1 WARNING, 1 SUGGESTION

Mode `first`: the branch was rebased onto `main`, so the commit of the earlier pass below is no longer an ancestor. That section stays the record of that pass. This one concentrates on what changed since: the rebase, the fixes, the display mapping and the backlog. Base of the change: `origin/main`, 928c3bd5.

- WARNING, `docs/internal/backlog.md:117`: the entry "Some lines are not numbers" says that the `accurate` preset of `LsdCC`, `LsdCP` and `LsdEP` gives 3 lines with NaN on `resources/windmill.jpg`. With the presets now on `main`, no preset of any of the seven detectors gives one there. The entry's second half still holds: `LsdEL` and `LsdEP` give one at split distances of 4, 6 and 9.4 with their other parameters at the defaults. The same sentence in the outcome of task 2.2 (`tasks.md:40`) is the record of that run and may stay.
- SUGGESTION, `docs/internal/backlog.md:120`: "Two layers of `LsdBurns` are always black" is too strong. On `resources/windmill.jpg` with default parameters, `pmap` and `spmap` hold 11545 and 11710 nonzero pixels of 134400; on a plain square they are all 0. `getArea` clears only the areas grown from a strong pixel, so the maps keep the leftovers. The defect stands, its description does not. The outcome of task 3.2 (`tasks.md:57`) says "on every probed image", which this image contradicts.

The earlier findings:

- Request order (`protocol.py`): fixed. The number is taken under the lock. 150 rounds of 12 detections racing behind a held turn, with a thread switch every microsecond, kept the queue in order and ran exactly one detection each. No committed test covers the race.
- D-001: accepted, with a `Reviewed:` line. No decision is open.
- "Leaves the session as it was" (`session.py`, `README.md`): the exception for a failing detection is documented. The integer of more than 4300 digits still raises `ValueError` from the session, and the request interface answers it; not worth another change.
- `float64` range beyond a double (`filter_binding.cpp`): fixed. With a build of the current source, -1.7e308, 0 and 1.7e308 map to 0, 128 and 255, NaN and both infinities map as documented, and an array of 40 rows maps as its small-range counterpart does. The path for every other range is unchanged.

What was checked:

- Completeness: all 11 tasks are ticked. No `Deferred:` line.
- Correctness: `git range-diff` shows the six commits of the earlier pass unchanged by the rebase, so its result on requirements and scenarios stands. The one test with a preset value written into it reads the file now. Every preset on `main` lies inside the session's bounds and ran on all seven detectors. The preset, layer and supersession tests passed again, 94 tests.
- Coherence: the README, ADR 0100 and the proposal's Decisions match the changed code. The document lister ran against `origin/main` with the terms `lsfm_analyzer` and `to_display`; the unchanged documents it lists only name a changed file, and none describes old behavior. The backlog's note on the Qt application agrees with `docs/LICENSES.md`.
- `openspec validate --strict`, `task-format-check`, `lint-spell` and `python -m tools.planning.decisions check` and `open` passed.
- Left to CI, not run here: the full `check`. On f59b19e the `gate` job passed its lint, formatting, types, tests and build steps, and the `cpp` job passed too. Only `decisions.md` and `docs/internal/backlog.md` changed after it, and no CI has run on 24bb4ca.
- Not run: the benchmark and the sanitizers. The benchmark's numbers predate the change to the display mapping, which adds one check per call.

## 2026-12-26 -- openspec-verify -- 45b6f4f -- 0 CRITICAL, 2 WARNING, 2 SUGGESTION

Mode `first`, no earlier pass. Base of the change: `ea858709`, the head of the unmerged pull request it sits on.

- WARNING, `python/lsfm_analyzer/protocol.py:363`: a request takes its number before it holds the lock and joins the queue at line 366. Where a thread is preempted between the two, a later detection queues ahead of it with the higher number, and neither replaces the other. Reproduced with a forced switch: both waiting detections ran, against the requirement "One request at a time, and the newest detection wins". The README asks a host not to let two calls race, but for their order only. Taking the number under the lock fixes it.
- WARNING, `decisions.md`, D-001 (parameter values that crash a detector are refused) is open: `openspec-walkthrough` settles it, and `openspec-archive` refuses until then.
- SUGGESTION, `python/lsfm_analyzer/session.py:84` and `python/lsfm_analyzer/README.md:35`: "a faulty call raises `AnalyzerError` and leaves the session as it was" does not hold twice. A detection that fails inside the detector drops the earlier lines, and an integer of more than 4300 digits raises `ValueError`, because the message cannot write it. The request interface answers both with an error.
- SUGGESTION, `libs/imgproc/python/src/filter_binding.cpp:294`: a `float64` array whose range overflows a double (-1.7e308 to 1.7e308) becomes all 0, while the returned range says otherwise. No detector gives such a layer.

What was checked:

- Completeness: all 11 tasks are ticked. No `Deferred:` line.
- Correctness: every requirement is covered by a group, and every scenario has a test in the classes its tasks name. The supersession tests queue one request after the other, so they do not reach the first finding.
- Coherence: the code follows the proposal's Decisions and ADR 0100. The operations, fields, limits and threading rules in the package README match `protocol.py` and `session.py`. The bindings release the interpreter lock during a detection, which supersession depends on. The document lister ran against the base above with the terms `lsfm_analyzer` and `to_display`; no unchanged document describes old behavior.
- `openspec validate --strict` and `task-format-check` passed.
- `check` ran in full, because files outside the `Change:` lines changed (`.ruff.toml`, `filter_binding.hpp`, `module_le_imgproc.cpp`), and reached its last step: 1852 Python tests passed and 13 were skipped for missing datasets or modules this repository lacks; 120 Bazel tests passed and the CUDA one was skipped; clang-tidy had no finding in 137 files. The six test targets of the two packages passed again without the cache.
- Not run: the benchmark, whose recorded numbers stand, and the sanitizers. No CI has run on this commit as part of this check.

## 2026-12-26 -- fresh-context reviewer (task loop) -- b3b776a.. -- WP-004 A front end talks to the session

- `fix`, medium, `libs/imgproc/python`: no test mapped more than one block of rows. One does.
- `fix`, low, `python/lsfm_analyzer/protocol.py`: an interrupt could leave a ticket in the queue and block the handler, and an interrupted newer detection still replaced the older one. Both fixed.
- `fix`, low, same file: an error text quoted the request's value without a limit. It is cut at 500 characters.
- `fix`, low, `python/lsfm_analyzer/README.md`: the pixel limit was stated too strongly, and the speed section did not say which layer misses the target. Fixed.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 6dc2862.. -- WP-003 A result is inspected

- `fix`, low, `libs/imgproc/python/src/filter_binding.cpp`: the scaling to 8 bit works in single precision, so a very large or very small range did not reach 255. It is scaled in double first.
- `fix`, low: the black `pmap` and `spmap` layers of `LsdBurns` were named only in the change folder. They are on the backlog.

## 2026-12-26 -- fresh-context reviewer (task loop) -- aee4e57.. -- WP-002 A session is tuned

- `fix`, high, `python/lsfm_analyzer/session.py`: values inside the first table of bounds still crashed a detection: a minimum of 65536 pixels, segments of one pixel on `LsdCC`, a huge number of partitions and a coarse Hough step on a small image. The bounds are tighter now.
- `fix`, high, `python/lsfm_analyzer/tests/test_session.py`: no test ran a detection at the edges of the table. One does, in a process of its own.
- `fix`, medium: the library never reads the `angle_th` of `LsdFBW` that is set after construction. It is on the backlog already and named in the task's outcome.
- `fix`, low: the outcome, the backlog entry and D-001 did not reflect the bounds, and the new tests sat below the main block. Fixed.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 6b7b867005ca4f95ce768429f4cd5159c188a39f.. -- WP-001 A session detects lines

- `fix`, high, `python/lsfm_analyzer/session.py`: from a width of 32767 four detectors access memory out of bounds, because they keep row offsets in 16 bit. A detection refuses such an image now; the library defect is on the backlog, together with the one on sides of 1 pixel.
- `fix`, medium, same file: `LsdFBW` wrote the size derived from the first image into its parameter, which then held for later images. The session sets it back.
- `fix`, low, `python/lsfm_analyzer/tests/test_session.py`: the test of the smallest image used flat images only. A textured case was added.
