# Python Evaluation Tools

Python utilities for processing evaluation results and optimizing LSD detector parameters.

[← Back to Evaluation](../README.md)

## Tools

All tools are in [tools/](tools/).

| Script | Description |
|--------|-------------|
| [optimize_presets.py](tools/optimize_presets.py) | Optimize LSD detector parameters over image databases to generate Fast/Balanced/Accurate presets |
| [detector_statistics.py](tools/detector_statistics.py) | Compute detection statistics for LSD detectors across benchmark datasets |
| [parameter_search_report.py](tools/parameter_search_report.py) | Compare the line analyzer's parameter search with the "balanced" presets on York Urban |
| [stereo_lines_report.py](tools/stereo_lines_report.py) | Score the line analyzer's stereo matchers and 3D lines on Middlebury |
| [lbd_benchmark.py](tools/lbd_benchmark.py) | Benchmark LBD descriptor matching accuracy + runtime across HPatches sequences |
| [lbd_param_sweep.py](tools/lbd_param_sweep.py) | Parameter sweep for LBD `numBand` / `widthBand` configuration |
| [junction_benchmark.py](tools/junction_benchmark.py) | Score the junctions of `LineGraph` on Wireframe, York Urban and a rendered scene |
| [line_graph_benchmark.py](tools/line_graph_benchmark.py) | Compare matching line graphs with matching LBD descriptors alone on HPatches, ETH3D and rendered views |
| [point_matches.py](tools/point_matches.py) | Match the photos of the line graph benchmark with LoMa or SIFT, for its `--points` |
| [disk_descriptors.py](tools/disk_descriptors.py) | Describe the segments of the line graph benchmark with DISK, for its `--descriptors` |
| [line_joining_report.py](tools/line_joining_report.py) | Score joining detected lines and filtering them by their NFA on York Urban ([report](../../docs/results/line-joining.md)) |
| [multiview_report.py](tools/multiview_report.py) | Measure the 3D lines of several views on the synthetic scene ([report](../../docs/results/multiview-lines.md)) |
| [refinement_report.py](tools/refinement_report.py) | Measure what `PrecisionOptimize` gains on detected lines ([report](../../docs/results/line-refinement.md)) |
| [descriptor_report.py](tools/descriptor_report.py) | Score the left-right and the generic descriptors on HPatches ([report](../../docs/results/line-descriptors.md)) |
| [runtime_summary.py](tools/runtime_summary.py) | Average the run times of `eval_performance` per data set and print the tables of the report ([report](../../docs/results/thesis-runtime.md)) |
| [table_diff.py](tools/table_diff.py) | Say how far two tables of the thesis programs are apart ([report](../../docs/results/thesis-tables.md)) |
| [chart_plot.py](tools/chart_plot.py) | Parse Excel chart XML files and render publication-quality charts using matplotlib |
| [csv_table.py](tools/csv_table.py) | Convert CSV files into formatted PDF tables using ReportLab (simple and scientific styles) |
| [replace_underscore.py](tools/replace_underscore.py) | Replace underscores with hyphens in LaTeX `\label{}` and `\ref{}` commands |
| [reconstruction_benchmark.py](tools/reconstruction_benchmark.py) | Benchmark 3D line reconstruction pipeline: detection, matching, and triangulation on MDB stereo pairs |
| [diag_stereo.py](tools/diag_stereo.py) | Diagnose stereo matching in `reconstruct_lines_stereo` on a single MDB scene |

## Preset Optimization

The `optimize_presets.py` script runs parameter optimization for all 9 LSD detectors, and
for the 15 `LSD EL` variants of the [Line Analyzer](../../apps/line_analyzer/README.md),
using ground truth line segment annotations. Three presets per detector are generated:

- **Balanced** — the best F1 (harmonic mean of P and R) among the parameter sets
  that give at most `--max-lines` lines per image. The shipped presets allow 400 on
  photos of 640 x 480 px, because more lines slow down whatever uses them.
- **Accurate** — the best Recall (find all lines) among those that keep three
  quarters of the precision of "balanced" (`--min-precision-share`), without a limit
  on lines. The set with the best recall of all reports mostly wrong lines.
- **Fast** — the best Precision (fewer, confident lines) among those that find at
  least half of what "balanced" finds (`--min-recall-share`), within `--max-lines`.
  The most precise set of all often finds almost nothing.

### What counts as found

`--measure` chooses how detections are compared with the annotation:

- `coverage` compares lengths (`CoverageMeasure` of
  [algorithm](../../libs/algorithm/README.md#coveragemeasure)). It is what the shipped
  presets are chosen by, and it needs an annotation of every line.
- `endpoints`, the default, compares whole segments by their endpoints
  (`AccuracyMeasure`).

York Urban's own annotation and Wireframe mark only the main lines of buildings and
rooms, about one line in six on York Urban. A search on them counts most lines a
detector finds as wrong and chooses settings that find too little. The presets are
therefore searched on the annotation of the York Urban photos that marks every line, on
the 51 photos of York Urban's own training split. The other 51 show how well they do on
photos the search did not see:

```bash
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_lines_test_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --measure coverage --jobs 4 --score $PWD/resources/presets/lsd_presets.json
```

### How the search works

Every detector tries `--samples` random parameter sets of its whole search space,
and then as many again near the best three. The presets are chosen among all of
them. `--jobs` shares the images between processes without changing the result.

The search spaces are in
[`lsd_search_spaces.json`](../../resources/presets/lsd_search_spaces.json): per
detector the parameters with their type, ends and step. The parameter search of
[`lsfm_analyzer`](../../python/lsfm_analyzer/README.md#parameter-search) reads
the same file.

The variants (`"LsdEL SUSAN"`, `"LsdEL PCLG"`, ...) differ from `LsdEL` only in what
finds the edges, but every gradient, quadrature filter and phase congruency has a
magnitude of its own and needs thresholds of its own. The `el_variants` module
binds the classes of `lsd/lsd_el_variants.hpp` and `lsd/lsd_el_susan.hpp`, which
the analyzer uses too. Its filters keep the response to an image, so that trying
another threshold costs little. The module links the SUSAN gradient, which is
not under the MIT license, and is part of no wheel.

### Prerequisites

Download at least one dataset with ground truth annotations:

```bash
# The York Urban photos with every line marked (102 images, recommended)
./tools/scripts/setup_york_urban_lines.sh

# York Urban Line Segment Database, the same photos with their main lines
./tools/scripts/setup_york_urban.sh

# Wireframe Dataset (462+ images, larger)
./tools/scripts/setup_wireframe.sh
```

### Usage

```bash
# Quick test on one detector (50 random samples)
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --measure coverage --max-lines 400 --detectors LsdFGioi --samples 50

# One variant of the Line Analyzer
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --measure coverage --max-lines 400 --detectors "LsdEL SUSAN" --samples 50

# The shipped presets (500 samples each) in 4 processes
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --measure coverage --max-lines 400 \
    --samples 500 --jobs 4 --output $PWD/resources/presets/lsd_presets.json

# Two datasets with their main lines, by endpoints
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_gt.csv \
                   $PWD/resources/datasets/ground_truth/wireframe_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
                $PWD/resources/datasets/Wireframe/images \
    --samples 300 --jobs 4
```

### Output

JSON file with optimized parameters per detector and profile:

```json
{
  "metadata": { "num_images": 51, "num_samples": 500, "measure": "coverage", ... },
  "detectors": {
    "LsdCC": {
      "fast":     { "params": { "nms_th_low": 0.088, ... }, "score": 0.94, ... },
      "balanced": { "params": { "nms_th_low": 0.029, ... }, "score": 0.69, ... },
      "accurate": { "params": { "nms_th_low": 0.026, ... }, "score": 0.82, ... }
    },
    ...
  }
}
```

`score` is the one the preset is chosen by. `precision`, `recall`, `f1` and
`lines_per_image` stand beside it.

## LBD Descriptor Benchmark

The `lbd_benchmark.py` script evaluates both the internal float LBD and OpenCV's
binary LBD across all curated architectural HPatches sequences, reporting accuracy
and runtime per difficulty level.

> **Extensive documentation:** See [`tools/LBD_BENCHMARK.md`](tools/LBD_BENCHMARK.md)
> for full architecture details, methodology, output format, and extension guide.
>
> **Latest results:** See [LBD Descriptor Benchmark](../../docs/results/line-descriptors.md).

### Prerequisites

```bash
./tools/scripts/setup_hpatches.sh
```

### Usage

```bash
# Run full benchmark (10 sequences x 5 difficulty levels = 50 pairs)
bazel run //evaluation/python:lbd_benchmark

# Custom difficulty range and descriptor parameters
bazel run //evaluation/python:lbd_benchmark -- \
    --idx-range 2 4 --num-band 11 --width-band 7 --top-k 50
```

## LBD Parameter Sweep

The `lbd_param_sweep.py` script tests multiple `numBand` / `widthBand`
combinations and reports accuracy for each configuration.

### Usage

```bash
# Default 6 configurations on idx 2-4 (30 pairs per config)
bazel run //evaluation/python:lbd_param_sweep

# Custom configurations and full difficulty range
bazel run //evaluation/python:lbd_param_sweep -- \
    --params 9,7 11,7 13,9 --idx-range 2 6
```

## Junction Benchmark

The `junction_benchmark.py` script scores the validated junctions of
`LineGraph`, built from `LsdEL` segments, at 3 and 5 px. The known junctions are
those that the annotated segments of the Wireframe and York Urban photos imply,
and the visible corners of a rendered 3D scene. It prints precision and recall
beside those of randomly placed junctions, and for photos also for junctions
with longer segments only.

> **Latest results:** See [Line Graph Report](../../docs/results/line-graph.md).

### Prerequisites

```bash
./tools/scripts/setup_wireframe.sh
./tools/scripts/setup_york_urban.sh
```

A photo set that is missing is skipped with a warning.

### Usage

```bash
# All images
bazel run //evaluation/python:junction_benchmark -- --jobs 4

# Quick check on 20 images per set
bazel run //evaluation/python:junction_benchmark -- --limit 20
```

## Line Graph Benchmark

The `line_graph_benchmark.py` script matches the same `LsdEL` segments by LBD
alone, with the graph descriptor added, and with `LineGraphMatcher`. It scores
the ranked matches on ten HPatches sequences of buildings, on photos of eight ETH3D
scenes with depth and on rendered views of a 3D scene, by average precision, best F1 and the precision of the 30 best.
With matched points of the two photos, from a point matcher, it also scores
`LineGraphMatcher` with those points.

> **Latest results:** See [Line Graph Report](../../docs/results/line-graph.md#matching).

### Prerequisites

```bash
./tools/scripts/setup_hpatches.sh

# About 1.3 GB per scene to download, for non-commercial use only
./tools/scripts/setup_eth3d.sh --depth \
  --scenes courtyard,delivery_area,electro,facade,kicker,office,pipes,terrace
```

A photo set that is not there is skipped, ETH3D also if one of the scenes is
missing. The rendered views need no download.

### Usage

```bash
# Everything, optimized: matching is slow in a default build
bazel run -c opt //evaluation/python:line_graph_benchmark -- --jobs 4

# Some sequences and scenes
bazel run -c opt //evaluation/python:line_graph_benchmark -- --sequences v_london v_wall --scenes pipes

# With matched points: write the photos, match them, pass the matches back
bazel run -c opt //evaluation/python:line_graph_benchmark -- --write-photos /tmp/photos
uv run --script evaluation/python/tools/point_matches.py /tmp/photos /tmp/points
bazel run -c opt //evaluation/python:line_graph_benchmark -- --points /tmp/points --jobs 4

# Only time the matching of the HPatches graphs, on 1 and 4 threads
bazel run -c opt //evaluation/python:line_graph_benchmark -- --timing
```

`--write-photos` writes `<pair>_a.png`, `<pair>_b.png` and the segments of both.
`--points` reads one `<pair>.npy` per pair, an array (N, 4) of
`x_a, y_a, x_b, y_b` with the center of the first pixel at 0, from
`point_matches.py` or a point matcher of your own. The row with points shows where
every pair has a file. `--variants` adds other settings of the matcher with these
points, and `--descriptors DIR` the descriptors that `disk_descriptors.py` writes.
The [report](../../docs/results/line-graph.md#points-from-a-point-matcher) has the
commands of its tables.

## Other Tools

pandas and reportlab are not dependencies of the project, so `uv run --with` adds
them for the call.

```bash
# A bar or line chart from a Word chart XML or a CSV file, as PDF
# (with a .csv output, the data as CSV)
uv run --with pandas python evaluation/python/tools/chart_plot.py chart.xml plot.pdf --chart_title "Results"

# CSV to PDF table, ';' separated unless --sep says otherwise
uv run --with pandas --with reportlab python evaluation/python/tools/csv_table.py results.csv table.pdf --style scientific

# Replace '_' with '-' in LaTeX \label and \ref; the old file stays as document.tex.bak
uv run python evaluation/python/tools/replace_underscore.py document.tex
```

## Stereo Lines Report

`stereo_lines_report.py` measures the matchers of `lsfm_analyzer.Pair` and the 3D
lines made of their matches on the Middlebury training scenes. The
[report](../../docs/results/stereo-lines.md) says what each table means.

```bash
./tools/scripts/setup_mdb_dataset.sh --resolution Q
bazel run -c opt //evaluation/python:stereo_lines_report -- \
    --data $PWD/resources/datasets/MDB/MiddEval3-Q   # --table defaults, min-angle, helper
```

## Page Timings

`page_timings.py` times the Line Analyzer's page in a headless Chromium, from a
person's action to the drawn answer: detection, a click on a line, parameter
changes, tools, ground truth and two pictures. Its times are those of the
[analyzer's README](../../python/lsfm_analyzer/README.md#speed).

```bash
python3 -m tools.ci.targets run "BAZEL_FLAGS=--compilation_mode=opt" bindings-env
PYTHONPATH=python uv run python -m evaluation.python.tools.page_timings \
    --scenes $PWD/resources/datasets/MDB/MiddEval3-Q
```

## 3D Line Reconstruction Benchmark

The `reconstruction_benchmark.py` script evaluates the full stereo line
reconstruction pipeline on Middlebury stereo pairs, measuring detection
throughput, matching quality, and triangulation accuracy.

### Prerequisites

```bash
./tools/scripts/setup_mdb_dataset.sh
```

### Usage

```bash
# Quick benchmark on default MDB scenes (Half resolution)
bazel run //evaluation/python:reconstruction_benchmark

# Select specific scenes
bazel run //evaluation/python:reconstruction_benchmark -- \
    --scenes Adirondack Jadeplant Piano

# Compare triangulation methods
bazel run //evaluation/python:reconstruction_benchmark -- \
    --methods midpoint plane opencv

# With the neighbor check, which drops 3D lines whose depth no neighbor shares
bazel run //evaluation/python:reconstruction_benchmark -- --neighbor-check
```

## Stereo Matching Diagnostics

The `diag_stereo.py` script is a developer diagnostic tool that runs stereo
matching on a single MDB scene and prints summary statistics for inspecting
filter and matcher behavior during development.

### Usage

```bash
bazel run //evaluation/python:diag_stereo
```

## Dependencies

- `le_algorithm`, `le_lsd`, `le_lfd`, `le_geometry` — Native pybind11 modules (Bazel-managed)
- `lsfm` — Python package with `data`, `reconstruction`, and `synthetic` utilities (in `python/lsfm/`)
- `numpy` — Numerical arrays
- `Pillow` — Image loading (LBD scripts)
- `matplotlib` — Chart rendering
- `pandas` — Data manipulation
- `reportlab` — PDF table generation

Dependencies are managed in the project's [pyproject.toml](../../pyproject.toml) via `uv`.

## Related

- [LBD Benchmark Documentation](tools/LBD_BENCHMARK.md) — Extensive documentation for the LBD benchmark and comparison scripts
- [Results](../../docs/results/README.md) — The reports measured with these tools
- [evaluation/performance](../performance/) — C++ performance benchmarks (generates CSV results)
- [evaluation/thesis](../thesis/) — C++ precision evaluations (generates CSV and image results)
- [libs/lfd](../../libs/lfd/) — C++ LBD descriptor implementation
- [libs/algorithm](../../libs/algorithm/) — C++ parameter optimizer library
- [libs/algorithm/python](../../libs/algorithm/python/) — Python bindings for the optimizer
- [Resources](../../resources/README.md) — Datasets, ground truth annotations, presets
- [Main README](../../README.md) — Project overview
