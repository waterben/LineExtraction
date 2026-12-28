# Review

## 2026-12-28 -- openspec-verify -- 7ed19ca -- 0 CRITICAL, 0 WARNING, 1 SUGGESTION

Mode: first, because the branch was moved onto `main` and the commit of the
earlier pass is no longer an ancestor. Recommended for verify: opus
(claude-opus-5-5, effort medium); this turn ran claude-sonnet-5-6.

### CRITICAL

None. The two sentences of `third-party/contrib/README.md` were approved and
name `le_lsd_susan`.

### WARNING

None. The decisions are accepted, and a color mask and rejection that would not
return together are refused when they are set.

### SUGGESTION

- No test holds `le_lsd_susan` apart from the AGPL code ("The contrib wheel
  declares its detectors"); checked by `bazel cquery somepath`, empty, in the
  earlier pass, and its `BUILD.bazel` rule has not changed since.

### Checks

- All tasks ticked, no `Deferred:` line, no `defaulted` entry, decision log
  well formed with nothing open.
- Documents: the root README's two counts of the `le_lsd` detectors were stale
  and no longer give a number.
- `check` passed (exit 0) on 7ed19ca: 3,170 Python tests with 16 skipped, and
  the Bazel tests.
- Left to CI: the CI run itself and the sanitizers, which this diff under
  `libs/` calls for before the merge.

## 2026-12-28 -- openspec-verify -- 9cf4025 -- 1 critical, 11 warnings, 2 suggestions

Mode: first. Base: 80cc99f, the change's own work on a stacked branch.
Recommended for verify: opus (claude-opus-5-5, effort medium); this turn ran
claude-sonnet-5-6.

### CRITICAL

- C1 `third-party/contrib/README.md:84` says `lsfm_contrib_wheel` packages
  `le_lsd_contrib` and `le_imgproc_contrib`; it also packages `le_lsd_susan`
  (research use only). Line 54 likewise omits `lib_lsd_susan` and
  `le_lsd_susan` as users of SUSAN. The approval of task 4.3 covered the table
  alone, so this edit needs a person's approval (`vendored-code`).

### WARNING

- W1 D-001 is `open` (detector names, double only, no `LsdEDTA`).
- W2 D-002 is `open` (a profile leaves a variant's `grad_kernel_size`).
- W3 D-003 is `open` (a profile is applied by a button).
- W4 D-004 is `open` (only `LsdEL RCMG` reads color).
- W5 D-005 is `open` (installing `lsfm-contrib` offers its detectors).
- W6 D-006 is `open` (SUSAN has a module of its own).
- W7 D-007 is `open` (contrib detectors keep Python's lock).
- W8 D-008 is `open` (phase congruency takes 1 to 16 scales).
- W9 D-009 is `open` (display controls and their defaults).
- W10 D-011 is `open` (bounds of the RCMG mask and rejection).
  W1 to W10 go to `openspec-walkthrough`; the archive refuses while one stands.
- W11 `libs/imgproc/include/imgproc/rcmg.hpp:168`: the session accepts
  `grad_mask_size` 15 with `grad_rejection` 100 on `LsdEL RCMG`, shows both as
  set, and only `detect` refuses them. The delta "Parameters are described and
  set" says a value on which the detector would not return is rejected with all
  values as before. Probed through `Session`. Either `set_parameters` refuses
  the pair or the requirement says where it is refused (`openspec-update`).

### SUGGESTION

- S1 `README.md:206` and `:260` still give `le_lsd` 9 detectors; the count
  already included the two contrib ones before this change.
- S2 No test holds `le_lsd_susan` apart from the AGPL code ("The contrib wheel
  declares its detectors"); checked here by `bazel cquery somepath`, empty.

### Checks

- All tasks ticked; every `Covers:` name is a requirement and every requirement
  is covered; every scenario has a test; no `Deferred:` line; no `defaulted`
  entry.
- `openspec validate --strict` and `task-format-check` pass.
- `check` passed (exit 0), run because the branch touches paths outside the
  tasks' `Change:` lines (`.ruff.toml`, `README.md`, `widget.py`, `test_tools.py`,
  `test_widget.py`); 140 browser tests among it.
- Documents listed against 80cc99f: none shown `unchanged` describes the old
  behavior.
- A sweep of extreme values over each parameter of the three contrib detectors
  through `Session`: no crash or hang.
- Left to CI: the CI run itself and the sanitizers, which this diff under
  `libs/` calls for before the merge.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 6f9b43a.. -- WP-004 lsfm-contrib brings its detectors

- fix: a boolean in a preset or profile set any whole-number parameter. Only
  the switch `validate` takes one.
- fix: the README's list of contrib wrappers missed the SUSAN variant.
- decide: `third-party/contrib/README.md` still says in two places that the
  wheel and SUSAN's users are the old modules; the approval covered the table
  only. Asked.

## 2026-12-28 -- fresh-context reviewer (task loop) -- 916f3d2.. -- WP-003 The page shows them

No finding.

## 2026-12-27 -- fresh-context reviewer (task loop) -- a30bea6.. -- WP-002 The session and the server offer them

- fix: two packages declaring one detector name replaced each other in the
  order they were found. The first by object is taken and the other logged.

## 2026-12-27 -- fresh-context reviewer (task loop) -- 39388cd.. -- WP-001 The bindings have every MIT detector

- fix: the gradient mask of RCMG and RMG had no upper bound and could hang or
  exhaust memory. It is capped.
- fix: `segment_map()` of a variant was not empty before the first `detect`.
