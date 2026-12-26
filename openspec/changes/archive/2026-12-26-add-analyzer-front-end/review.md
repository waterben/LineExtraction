# Review

## 2026-12-26 -- openspec-verify -- 2610215 -- 0 CRITICAL, 1 WARNING, 3 SUGGESTION

Mode `first`: no earlier pass; the whole change was checked against `origin/main`. The branch's three earlier commits, which record and archive the change before this one, are expected and were not graded.

- `WARNING` `proposal.md:73` The Speed decision says the page must not be slower than the Qt application, measured and reported. Only the page was measured (24 ms from the click to the finished drawing); the application was not, as tasks 2.3 and 4.2 and `docs/internal/backlog.md:52` say, so the comparison is unproven. Suggested: `openspec-update` to state the decision as what was measured, or a measurement of the application.
- `SUGGESTION` `python/lsfm_analyzer/tests/test_wheel.py:49` No automated test installs the wheels: the scenario "An installed wheel works on its own" is held in parts by `test_wheel`, `TestPresets` and `TestCommand`, and as a whole only by a run by hand. That run was repeated in this pass and holds.
- `SUGGESTION` `python/lsfm_analyzer/web/viewer.ts:265` Nothing handles a WebGL context the browser takes away, as it does where a page has too many: the canvas of an older view in a long notebook would stay blank without a message. Read from the code, not reproduced.
- `SUGGESTION` `.agents/skills/building/SKILL.md:30` The skill does not name the one compile step this change adds, `web`, with its check `web-check`. What it says stays true, since the compiled script is committed.

Completeness: 9 of 9 tasks ticked, no `Deferred:` line, no `decisions.md`. Correctness: all 9 requirements are on a `Covers:` line, and each scenario has a passing test, the wheel's as said above. Coherence: the code follows the proposal's other decisions and ADR 0101; every document the Impact list names as stale is changed, and no unchanged document the lister names was found to describe old behavior, from what each says about the changed paths and terms.

Checks on 2610215: `openspec validate --strict` and `task-format-check` pass. The full `check` passes, exit 0, run because the change adds a toolchain: pytest 1974 passed and 15 skipped, `bazel test` 123 passed and 1 skipped, `core-build` 114 of 114, `test-browser` 45 passed, and `web-check`, `license-check`, `test-notebooks`, the linters, formats, types and builds clean. Both release wheels in an empty environment: every preset of the 7 detectors applied and detected, and the command served the page and the script and refused a socket without the token. Not run: sanitizers and coverage, as asked.

Since this pass: the page was timed on the images of the earlier application measurement (same line counts), which settles the warning, and the lost WebGL context is in the backlog.

## 2026-12-26 -- fresh-context reviewer (task loop) -- a9a051e.. -- WP-004 It ships and is documented

- `fix` Nothing held the wheel's contents: `test_wheel` checks its file names, the `lsfm==` requirement, the command and the license; it builds no empty `__init__.py`, which in a reused sandbox emptied the package's source file.
- `fix` The `python/BUILD.bazel` docstring built the analyzer wheel without optimization: it passes `--config=release` as the others do.
- `fix` `traitlets` is imported directly but was not required: in the wheel's requirements and in the lists of `docs/LICENSES.md` and `docs/BAZEL.md`.
- `fix` Nothing said where the wheel installs: `docs/BAZEL.md` names CPython 3.12 on Linux, and the package README the glibc 2.38 a release wheel needs.
- `fix` The backlog intro said its steps build on each other, which the new entries do not: each adds or closes something of its own.
- `fix` The `wheel` target searches the C++ roots alone and builds no wheel, an older defect: a backlog entry records it, and the target is unchanged.

## 2026-12-26 -- fresh-context reviewer (task loop) -- d6cb583.. -- WP-003 Notebooks and other pages embed it

- `fix` A change made in one view of a widget left the others with stale lines, so a selection there meant another line in Python: the widget tells the views of a changed session and the others read it without detecting, with tests.
- `fix` The element's plain `url` field hid the attribute, so setting the property did nothing and broke a later `setAttribute`: a `#url` field and a `url` accessor that reflects the attribute, also for a value set before the element is defined, with tests.
- `fix` The README claimed a still picture without a kernel: it shows where widgets cannot be rendered at all, JupyterLab without the model shows its own error, and after a kernel restart the cell is run again; the notebook's text says the same.
- `fix` A line clicked while a detection ran was applied to the new lines: a selection made among replaced lines is dropped, and one set in Python after `refresh()` stays, with a test that holds and releases the answers.
- `fix` Nothing asserted that a removed view or a changed `url` gives the WebGL context back: both assert that it is lost.
- `fix` `docs/JUPYTER.md` did not list the new notebook: added to its table.
- `fix` At notebook width the table's length and angle columns touched: the columns have a gap and the table keeps 380 px before the profile does, with a test.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 7c00a01.. -- WP-002 A person detects, tunes and inspects in a browser

- `fix` A control typed into and put back got no `change` and stayed marked as being edited, so no answer reached it: leaving it ends the mark and shows the value in use, with a test.
- `fix` The layer test and the one-value-at-a-time test raced the picture's fetch, which did not count as busy: it counts, the canvas names what it shows in `data-shown`, and the tests wait for exact texts at pixels that differ from their neighbors.
- `fix` The zoom test waited for the view to differ from `0.0` as Python writes it, which `0` always did: it compares with the attribute read before the wheel.
- `fix` No test covered a setting changed while a layer is shown, nor a failed detection: both added.
- `fix` `test-browser` named no `node` requirement although it runs `web-check`: `bazel node`.
- `fix` `test-browser` ran `playwright install --with-deps`, with `apt` and `sudo`, on every run: it installs only where Chromium cannot be launched, and `docs/development/ci.md` says so.
- `fix` Count assertions could pass on the count before: each expected count is asserted to differ from it.
- `fix` The Detect button's detection did not read as busy and showed no sign: the status turns busy and the button reads "Detecting...".
- `fix` A detection error stayed after a later success, a failed profile left the old one drawn, a failed detection said "0 lines", and close code 1009 read as a plain close: the error goes, the profile is cleared, the status says "Detection failed.", and the page says the image is too large and to reload.
- `fix` A wheel turn during a drag was undone by the next move, and the old detector's controls stayed usable while the new one was asked for: the drag pans by each step, and the parameter and preset controls are disabled until the answer.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 87d884f.. -- WP-001 The server carries the requests

- `fix` The command opened the page URL, so the token was on a command line other users can read: it opens a mode-0600 redirect file in a private temporary directory, removed on exit.
- `fix` `wait()` joined the thread, so on Python 3.12 Ctrl+C made `stop()` return early: `wait()` and `stop()` wait on an event set when the server has ended, tested with a real SIGINT.
- `fix` `http://[::1]:PORT` was an own origin although nothing listens there: left out of the own origins, still taken as `Host`.
- `fix` No test asserted the close code an idle client gets on stop: 1001 is asserted, and the README calls it best effort.
- `fix` The port-in-use test passed without the command exiting: it requires `SystemExit` with code 2.
- `fix` `--allow-origin` took `https://*` and an empty port: both are refused.
