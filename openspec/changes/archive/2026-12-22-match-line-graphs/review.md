# Review

## 2026-12-22 -- openspec-verify -- bd2c991 -- delta pass: no CRITICAL, 0 WARNING, 1 SUGGESTION

Mode `delta` (1 earlier pass, 7e952e6). The six files changed since are the fixes of that pass's findings: the test count is 63 in all three places, the report gives the size and content of the rendered views, recalls have one decimal place, the comment in `view()` says that short segments count as surroundings, and `README.md` lists the two benchmarks. Read by the run itself, not by a fresh reviewer. No code changed but one comment.

- `SUGGESTION` carried forward: the last work package's commit also changes headers that its `Change:` lines do not name; the Outcome of 4.2 says why.

All 8 tasks are ticked, there is no `decisions.md`, and `task-format-check`, `codespell` on the changed files, the API reference and `//libs/lfd:test_line_graph_matcher` pass. The document lister shows no document describing the old behavior. Left to CI: `make check` as a whole and the sanitizers.

## 2026-12-22 -- openspec-verify -- 7e952e6 -- first pass: no CRITICAL, 1 WARNING, 5 SUGGESTION

Mode `first` (0 earlier passes), against `origin/main` 6f10256, which the branch contains. Nothing was fixed.

- `WARNING` `libs/lfd/README.md:427`, `libs/lfd/python/README.md:377` and `:394`: they say `test_le_lfd` has 62 tests. It has 63, as the last test log and the Outcome of task 3.3 say.
- `SUGGESTION` `evaluation/python/reports/line_graph_report.md`, "What is compared": the size and camera of the rendered views are missing. They are 800 x 600 px with the ground shown, unlike the 640 x 480 px without ground of the junction part, which a reader would otherwise assume.
- `SUGGESTION` same file, both "Reading" parts, and `libs/lsd/README.md:349-354`: 48.5 is given as 48 %, but 63.5 and 33.5 as 64 % and 34 %. This may come from rounding the unrounded values; if not, make it alike.
- `SUGGESTION` `libs/lfd/include/lfd/LineGraphMatcher.hpp`, in `view()`: "All segments describe their surroundings, also those that are not matched" can be read as the opposite of what the code does now. Only the matched segments are described, by all segments around them.
- `SUGGESTION` `README.md:174`: the list of Python evaluation tools leaves out the two new benchmarks. What it says is still right.
- `SUGGESTION` `tasks.md`, WP-004: its commit also changes `LineGraphDescriptor.hpp`, `LineGraphMatcher.hpp`, their test and `libs/lfd/README.md`, which neither `Touches:` nor a `Change:` line of the package names. The Outcome of 4.2 names the two headers, and the tests of WP-002 and WP-003 were rerun afterwards, so no evidence is missing.

What was checked:

- **Completeness:** all 8 tasks are ticked, none has a `Deferred:` line, and every test they name exists.
- **Proposal and result:** everything under What Changes is there. The answer "yes" meets all three conditions: the average precision on the 50 HPatches pairs rises by 0.259 (0.15 asked), every level gains, and so do the rendered views (0.459 to 0.841). The sequences are those of the LBD benchmark. The rendered part rests on about 8 segments with a counterpart per view; the report and the backlog say that it is one small scene.
- **Decisions:** the code follows them. There is no `decisions.md`, so no decision is open.
- **Numbers:** the overall precisions in the report agree with their columns per level and pair counts. The figures in the READMEs, the backlog, the Outcomes and the commit messages agree with the report.
- **Documents:** all five that the proposal names are changed, and both finished backlog items are gone. Of the documents the lister shows as unchanged, those that touch on matching, junctions or evaluation (`README.md`, `docs/JUPYTER.md`, `libs/eval/README.md`, `libs/lsd/python/README.md`) were searched for such statements, not read in full; none is outdated. The others are listed only because they link to a changed file.
- **Whole branch:** the matcher, descriptor, binding, metrics and both benchmarks were read; no defect found. Nothing outside `openspec/` cites planning material. The name of the template appears in no change and no commit message.
- **Run now, passed:** `openspec validate --strict`, `task-format-check`, `proposals-check`, `adr-check`, `architecture-check`, `skill-refs-check`, `hollow-tests-check`, ruff (check and format) on the Python directories changed, `codespell` on the changed files, `git diff --check`.
- **Not run:** `lint-spell` as a whole fails here, because it reads the downloaded, untracked HPatches photos. Bazel tests, clang-tidy, mypy and the benchmarks were not run again: their passes on this content are taken from the Outcomes and from the main session. `make check` and the sanitizers are left to CI.

## 2026-12-22 -- fresh-context reviewer (task loop) -- f0a66ae.. -- WP-004 Compare graph matching with LBD alone

- `fix` `evaluation/python/tools/line_graph_benchmark.py`: the rendered views had the edges of the scene drawn into them, hidden ones too, so they did not test matching across depth. Fixed: clean views with occlusion, from all around the scene; the figures were measured again, and the top 30 is left out where there are too few segments.
- `fix` `evaluation/python/reports/line_graph_report.md`: the reading said more than the tables. Fixed: rewritten with the new figures, each statement limited to the set that shows it.
- `fix` same file and the tool: 750 is the number of segments of at least 15 px, not of all. Fixed.
- `fix` same file: the edge thresholds could be read as the defaults. Fixed: both are named.
- `fix` same file: the rule for segments on no listed line did not match the code. Fixed.

## 2026-12-22 -- fresh-context reviewer (task loop) -- d9559c3.. -- WP-003 Match the segments and junctions of two graphs

- `fix` `libs/lfd/tests/test_line_graph_matcher.cpp`: the tests passed without the neighbors' support, and hardly noticed a missing angle, offset or normalization term, or missing wrapping of angles. Fixed: `TellsEqualLookingSegmentsApart` leaves the graph descriptor out, and three tests compare distances with closed forms. Each of four such mutations now fails at least one test.
- `fix` `libs/lfd/include/lfd/LineGraphMatcher.hpp`: `directedSegments` built the turned segment by hand. Fixed: it calls `LineSegment::normalFlip`.
- `fix` `libs/lfd/python/src/line_graph_matcher_binding.cpp`: a failed conversion of the appearance array lost its error. Fixed; `test_failed_conversion_keeps_its_error`.
- `fix` `libs/lfd/include/lfd/LineGraphMatcher.hpp`: a `context_weight` beyond the range of float gave NaN distances. Fixed: the constructor refuses it; `RejectsBadOptions`.

## 2026-12-22 -- fresh-context reviewer (task loop) -- 24c48d1.. -- WP-002 Describe a segment by the segments around it -- clean

## 2026-12-22 -- fresh-context reviewer (task loop) -- 24c48d1.. -- WP-001 Score junctions on photos and rendered scenes

- `fix` `evaluation/python/tools/junction_benchmark.py`: the photo annotations put the center of the first pixel at 0.5 (Wireframe) and 1 (York Urban), the detector puts it at 0, so York Urban carried a 1.4 px error. Fixed: the annotations are moved to the detector's convention, all figures were measured again, and the same offset in the shared ground truth files is a backlog item.
- `fix` `python/lsfm/synthetic/evaluation.py`: an end beside another segment, within the tolerance of its end along it but farther from the end point itself, was neither. Fixed: a cluster lies on a segment anywhere between its ends; `test_end_beside_another_segment_near_its_end`.
- `fix` `evaluation/python/tools/junction_benchmark.py`: the projection of points was written again in NumPy. Fixed: `le_geometry.CameraHom_f64` projects them.
- `fix` `evaluation/python/reports/line_graph_report.md`: "falls to about a fifth" could be read as a fifth of the recall. Fixed: the figures are named.
