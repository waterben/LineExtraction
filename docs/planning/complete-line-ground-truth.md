# Tune the presets on images where every line is marked

Status: draft

## Summary

The images are not the first problem: York Urban and Wireframe mark only the main
structural lines, so the search punishes detectors for finding real lines. A second,
public annotation of the same York Urban photos marks 69,022 lines instead of 12,122.
A small trial search on it found settings that score 12 to 17 points more (F1 by
line length) on photos the search did not see. This proposal switches the search to that
annotation first, and then adds a small set of new images that are not buildings.

## Problem

The presets are chosen by F1 against marked lines, and a detection with no marked
partner counts as wrong. With one real line in about six marked, the best score goes to
strict settings that leave most lines out. More images of the same kind cannot change
that, which fits the earlier trials: four times the samples, or 500 more Wireframe
images, each gained about 0.001 F1 on three detectors.

Today's presets, scored on every third York Urban photo (34 photos):

| Detector, "balanced" | F1 today's way | Share of its lines that are real | Share of real lines it finds |
|---|---:|---:|---:|
| LsdFGioi | 0.219 | 0.90 | 0.43 |
| LsdFBW | 0.206 | 0.90 | 0.43 |
| LsdCC | 0.174 | 0.90 | 0.40 |
| LsdEDLZ | 0.165 | 0.92 | 0.38 |

The last two columns use the full annotation and measure length: a piece of a line counts
if it lies within 2 px and 10° of a line in the other set. Today "balanced" is a strict
preset, and "fast" finds only about a fifth of the line length (0.17 to 0.23).

Trial search: 150 random settings per detector on 26 photos, chosen by the length score,
then tested on 51 other photos:

| Detector | F1 of today's "balanced" | F1 of the new choice | Lines per photo, today and new |
|---|---:|---:|---:|
| LsdFGioi | 0.576 | 0.750 | 139 and 902 |
| LsdFBW | 0.574 | 0.733 | 177 and 863 |
| LsdCC | 0.557 | 0.688 | 175 and 538 |
| LsdEDLZ | 0.543 | 0.665 | 188 and 405 |

Limits of the trial: today's presets were tuned on all 102 photos, test photos included,
for a different target. All photos are still buildings and rooms. The length score does
not punish a line that is found in pieces or twice. On the 5 px endpoint score, which
does, the same choices also gain against the full annotation (0.18 to 0.35 for LsdFGioi
and LsdCC, 0.23 to 0.41 for LsdFBW, 0.19 to 0.28 for LsdEDLZ).

## What the repository has today

- The search picks "balanced" by F1, "accurate" by recall and "fast" by precision
  (`evaluation/python/tools/optimize_presets.py:325`), on York Urban alone
  (`evaluation/python/results.md:40`).
- A match needs both endpoints within 5 px on average, one detection per marked line
  (`libs/algorithm/include/algorithm/accuracy_measure.hpp:59`, `:164`). A line found in
  two halves counts as missed and as two errors.
- The converter reads York Urban and Wireframe only
  (`tools/scripts/convert_ground_truth.py:560`).
- The scene generator has boxes, pyramids and one church scene
  (`python/lsfm/synthetic/primitives.py:43`, `:132`, `python/lsfm/synthetic/scene.py:154`).
  Its brick and shingle patterns have no marked lines and do not lie on the surfaces
  (`docs/internal/backlog.md:27`), so it cannot serve as ground truth for this yet.
- Neither York Urban nor Wireframe states a license. Data sets are downloaded by script
  and never committed (`docs/LICENSES.md:96`).

## Options considered

### The data sets

Terms are as the data set's own page states them on 2026-12-26, except where noted.

| Source | Images | What is marked | Terms | Verdict |
|---|---|---|---|---|
| [York Urban, all lines](https://github.com/NamgyuCho/Linelet-code-and-YorkUrban-LineSegment-DB) (Cho, Yuille, Lee) | the same 102 photos | every line; downloaded and checked: 69,022 | none stated, as for York Urban | **use first** |
| Own set: our photos and CC0 photos, marked by us | 40 crops proposed | every line | ours | **use second** |
| Generated drawings and scenes | any number | exact | ours | **use second** |
| [T-LESS](https://bop.felk.cvut.cz/datasets/) and [HomebrewedDB](https://bop.felk.cvut.cz/datasets/) | video frames of objects on a table | object pose and CAD model, no lines | CC BY 4.0 and CC0 | later: real photos under free terms, but the lines must be computed and the background stays unmarked |
| [Hypersim](https://github.com/apple/ml-hypersim) | 77,400 rendered rooms | normals, depth, object ids per pixel | CC BY-SA 3.0; meshes must be bought | no: lines only by detecting them in those maps, and rooms again |
| [Infinigen](https://infinigen.org/) | generator | geometry | BSD 3-Clause | later: could replace our own scenes, but heavy to run |
| [Structured3D](https://github.com/bertjiazheng/Structured3D) | 196,000 rendered rooms | room structure | agreement form | no: rooms, main structure only |
| [HoliCity](https://holicity.io/) | London street views | CAD model of the city | non-commercial | no: buildings, coarse |
| [RoofSat](https://project.inria.fr/roofsat) | 550 satellite crops | roof lines | research only | no: roofs only |
| [CubiCasa5k](https://zenodo.org/records/2613548), [FloorPlanCAD](https://floorplancad.github.io/) | 5,000 and 15,663 floor plans | rooms and symbols | non-commercial | no: generated drawings give exact lines freely |
| [TTPLA](https://github.com/r3ab/ttpla_dataset) | 1,100 aerial photos | power lines as pixel masks | Apache-2.0 on the repository | no: only cables marked |
| [RailSem19](https://wilddash.cc/license/railsem19), [DDOS](https://arxiv.org/html/2312.12494v1) | 8,500 and 38,000 | rails; thin objects | non-commercial | no: one kind of line only |
| NKL ([paper](https://arxiv.org/abs/2003.04676)) | 6,500 | about two lines per image | not found | no: composition lines, not edges |
| [BIPED](https://xavysp.github.io/MBIPED/) | 250 street photos | edge pixels, no segments | non-commercial | no |

The search found no public set that is both varied and marks every line. That gap is why
own images are needed for variety.

### Option A: keep the presets as they are

Costs nothing. "Balanced" keeps missing more than half of the line length.

### Option B: more images with main lines marked

Already tried with Wireframe: about 0.001 F1. Any further set of this kind has the same
flaw.

### Option C: full annotation of York Urban with a length score

Small: one download script, one converter case, one new measure. Gained 12 to 17 points in
the trial. It stays limited to buildings and rooms.

### Option D: labels made by a neural detector

[DeepLSD](https://github.com/cvg/DeepLSD) and
[ScaleLSD](https://github.com/ant-research/scalelsd) (code under MIT) can mark any photo.
The presets would then copy the taste of another detector, and DeepLSD's training labels
come from LSD itself, which favors `LsdFGioi`. Useful only to suggest lines that a person
then corrects.

### Option E: new varied images

Generated images give exact lines, but only our idea of what images look like. Marked
photos are real, but cost time: York Urban has a median of 616 lines per photo, so whole
photos are too much work. Crops of 320 x 240 px have roughly 150.

## Recommendation

Do C first, then E, and retune after each. C is cheap and fixes the cause. E shows
whether the new presets also hold on images that are not buildings.

For E, about 40 crops in five groups of eight: machines and tools; screens, documents and
drawings; roads and aerial views; nature, with few or no lines; dark, noisy or blurred
photos. Generated drawings with blur, noise and JPEG loss come on top. Lines are
suggested by several detectors together and corrected by a person.

If the first retuning does not confirm at least 0.05 more F1 on photos left out of the
search, stop there and keep the current presets.

## Scope and non-goals

- In scope: a setup script and converter case for the full annotation; a length score in
  `libs/algorithm` with its Python binding; an option of `optimize_presets` to choose by
  it; a split into search photos and test photos; new presets and `results.md`; the entry
  in `docs/LICENSES.md`. Then the varied set.
- Not in scope: training a neural detector, changing any detector, and redistributing
  data that has no stated license.

## Risks

- **More lines per image.** The trial's choices return two to six times as many lines,
  many of them short, which slows matching and changes results for every user of
  "balanced". `results.md` must show line counts and times beside the scores. The search
  can cap the count, see question 1.
- **No stated license** for the full annotation. It is the same position as York Urban
  today: download by script, name the terms, commit nothing.
- **Dropbox link.** The annotation is hosted on one Dropbox link that worked on
  2026-12-26. The script needs the `--file` option the other scripts have.
- **Pixel offset.** The strongest gradient lies 0.5 to 0.75 px beside the annotated lines,
  so the converter must shift them. The trial used 0.6 px; measure it on all photos.
- **Bias of suggested lines** in our own set: a line no detector suggests is easily
  forgotten. Mark a few crops from scratch and compare.

## Open questions

1. What should "balanced" mean? -- recommended: the best length F1 with at most about 400
   lines per York Urban photo, because uncapped it returns up to 900. On the
   trial's search photos, a cap of 400 kept 10 to 12 of the points gained.
   "Accurate" then takes the best uncapped F1 instead of the best recall, which today
   returns up to 7,000 lines per photo.
2. Should the release wait for this? -- recommended: wait for the first step only,
   because new presets change every default result, and that is easier to explain in one
   release than in two.
3. Who marks the varied photos? -- recommended: Claude prepares the crops with suggested
   lines and Ben corrects them. A guess of 5 to 10 minutes per crop makes that 3 to 7
   hours, so start with 10 crops and see.
4. May the photos of the varied set be committed? -- recommended: yes, if they are Ben's
   own or CC0, because then the set is the first one that tests can use without a
   download.

## Next step

- Shape: two changes. First the full annotation, the length score and new presets, as one
  pull request. Then the varied set with a check of those presets, which depends on the
  first.
- Size and risk: the first is small to medium: one new C++ measure with binding and
  tests, one converter case, one script, a search of about two hours of computing on four
  cores by the times of the last one. It rewrites the recorded presets of all 24 detector
  variants, which is a planned change of a recorded contract. The second is mostly manual
  work.
- Schema: `strict` for the first change because it rewrites the recorded presets, `lean`
  for the second; the default model profile for both.
