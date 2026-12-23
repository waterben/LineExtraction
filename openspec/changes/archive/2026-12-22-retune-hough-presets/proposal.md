# Proposal

## Why

The binary edge map follows every edge its direction map holds since the fix of
`hysteresis_binary`, so `LsdHoughP` gets more edge pixels. Its scores in
`evaluation/python/results.md`, its presets in
`resources/presets/lsd_presets.json` and their copy in
`apps/line_analyzer/README.md` were measured before that. A run of the code
before the fix gives the recorded numbers to the last digit, and a run of
today's code gives others: the "accurate" preset falls from a recall of 0.039 to
0.030.

That comparison also shows that `results.md` states a matching threshold of
10 px, while its numbers are those of 5 px, the tool's default.

## What Changes

- `optimize_presets.py` searches the two edge thresholds of `LsdHoughP` as well,
  as it does for every other detector with these thresholds, and vote
  thresholds from 10 instead of 50. The votes of a whole line count, so a high
  threshold loses the short edges that no other edge continues.
- The "balanced" and "accurate" presets of `LsdHoughP` come from a new search with
  300 samples. **The parameters the analyzer sets for `LSD HOUGHP` change.** The
  "fast" preset keeps its parameters and gets the score they have now.
- `results.md` is measured again for all 9 detectors, on both photo sets, in one
  run on one machine, since its tables rank them by score and time. It states the
  threshold it uses and the commands that produce it.
- The analyzer's README gives the new `LsdHoughP` scores.

Non-goals: the presets of the other 8 detectors, whose recorded scores a new run
confirms to 0.002; the parameters `DetectorProfile` gives `LsdHoughP`; the
built-in defaults of the detector.

## Question

Does a new search find `LsdHoughP` presets that score better than the present ones
on the photos it searches, and on photos it does not see? Yes to both is the
answer that lands them.

Answer: yes for "balanced" and "accurate", no for "fast". Scores of the present
code, with the target of each preset (precision, F1, recall):

| Preset | York Urban, old | York Urban, new | Wireframe, old | Wireframe, new |
| --- | ---: | ---: | ---: | ---: |
| fast (not taken) | 0.036 | 0.056 | 0.053 | 0.103 |
| balanced | 0.024 | 0.029 | 0.025 | 0.042 |
| accurate | 0.030 | 0.098 | 0.041 | 0.090 |

The file keeps the scores of the search, 0.029380 and 0.097285, which the tool
takes before it rounds the parameters to 6 digits.

## Impact

- `evaluation/python/tools/optimize_presets.py`, `evaluation/python/results.md`,
  `resources/presets/lsd_presets.json`, `apps/line_analyzer/README.md`.
- `libs/lsd/README.md` calls `LsdHoughP` one of the fastest detectors, and
  `libs/algorithm/README.md` gives it parameter names it does not have; both are
  corrected.
- Consumers whose results move: the presets of the line analyzer, and programs
  that load `LsdHoughP` through `PresetStore`.
- `docs/internal/backlog.md` loses its item, and gains one on the search for
  "fast" presets.
- Lister terms: `LsdHoughP`, `lsd_presets`, `optimize_presets`,
  `detector_statistics`

## Decisions

- The search keeps the photos (York Urban), the matching threshold (5 px) and the
  seed (42) of the present presets, so the scores stay comparable.
- 300 samples, the tool's default, instead of the 10 the present presets were
  searched with: six parameters need more than 10 tries. `configs_evaluated` in
  the file says so for each detector, and the analyzer's README says that the
  other detectors were searched with 10.
- The "fast" preset stays. The search ranks it by precision alone, and its winner
  among 300 samples has a precision of 0.056 instead of 0.036, but finds 11 lines
  per York Urban image instead of 71, and 2 per Wireframe image instead of 37. A
  preset that finds almost nothing helps nobody.
- The presets were searched with the ranges, the sampler and the scoring of
  `optimize_presets.py`, spread over 4 processes and scoring all three targets in
  one pass. The tool itself, run with 10 samples, gives the scores and parameters
  that this search has among its first 10. The new entries have no
  `duration_seconds`, since the tool did not time them; nothing reads that field.
- The 50 Wireframe photos of `results.md` serve as the photos the search does
  not see.
- Profile balanced: the change replaces recorded measurements, so the review runs
  on the stronger model.
