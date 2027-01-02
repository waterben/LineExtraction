# Resources

Test images, evaluation datasets, ground truth annotations, and optimized detector presets used throughout the LineExtraction project.

## Directory Structure

```
resources/
├── BUILD.bazel              # Bazel filegroups
├── windmill.jpg             # Default test image
├── circle.png               # Bright disk on a dark background
├── office.png               # Office photo for demos and pipeline visualization
├── synthetic_simple.png     # Synthetic image with known line segments (6 GT segments)
├── synthetic_challenge.png  # More complex synthetic test image (31 GT segments)
├── synthetic_simple_gt.csv  # The line segments of synthetic_simple.png
├── synthetic_challenge_gt.csv  # Those of synthetic_challenge.png
├── help/                    # Help texts both Line Analyzers show
├── presets/
│   ├── lsd_presets.json     # Optimized detector parameter presets
│   └── lsd_search_spaces.json  # Parameters and ranges a search tries
└── datasets/
    ├── BUILD.bazel          # Bazel filegroups for all datasets
    ├── ground_truth/        # CSV ground truth annotations
    │   ├── york_urban_gt.csv        # 12,122 segments from 102 images
    │   ├── york_urban_lines_gt.csv  # 69,021 segments, every line in the same images
    │   └── wireframe_gt.csv         # 34,287 segments from ~5,000 images
    ├── noise/               # Synthetic noise test images
    ├── BSDS500/             # Auto-downloaded by Bazel (~50 MB)
    ├── HPatches/            # HPatches benchmark (setup script)
    ├── MDB/                 # Middlebury stereo (manual setup)
    ├── YorkUrban/           # York Urban DB (setup script)
    ├── Wireframe/           # Wireframe dataset (setup script)
    ├── ETH3D/               # ETH3D multi-view stereo (setup script)
    └── Hypersim/            # Hypersim synthetic indoor scenes (setup script)
```

## Help Texts

`help/` holds what the [web](../python/lsfm_analyzer/README.md) and the
[Qt](../apps/line_analyzer/README.md) Line Analyzer explain alike. A guide or a
README takes a text with a line `<!-- help:include path -->`, the path starting
at its own directory. The two apps draw Markdown with their own code, so a text
here keeps to `##` headings, paragraphs, flat lists with one line per item,
tables, fenced blocks, `code` and **bold**, without links, which lead elsewhere
in each app. `//python/lsfm_analyzer:test_shared_help` holds the texts to this.

## Test Images

| Image | Description | Used By |
|-------|-------------|---------|
| `windmill.jpg` | Default test image for examples | Most examples, CLI defaults |
| `circle.png` | Bright disk (value 200, radius 80) on a dark background (50), 256×256 | Noise, zero crossing and filter parameter programs |
| `office.png` | Office photo for demos and pipeline visualization | Defense slides, tutorials |
| `synthetic_simple.png` | Synthetic image with known line geometry | Accuracy tests, tutorials |
| `synthetic_challenge.png` | More complex synthetic test image | Challenge evaluations |

`synthetic_simple_gt.csv` and `synthetic_challenge_gt.csv` hold the edges of the
polygons those two images are drawn from, the shapes of
`tools/scripts/generate_example_gt.py`, which writes the two images and the two
files; a test fails where a file and its shapes differ. The web
[Line Analyzer](../python/lsfm_analyzer/README.md) and the
[Qt application](../apps/line_analyzer/README.md) load each with its image as the
`easy` and `hard` example.

## Datasets

### BSDS500 (Berkeley Segmentation Dataset)

**Auto-managed by Bazel** — no manual setup needed.

- **Source:** [github.com/BIDS/BSDS500](https://github.com/BIDS/BSDS500)
- **Size:** ~50 MB (auto-downloaded on first build)
- **Content:** 500 natural images with human-segmented boundaries
- **Use:** Performance benchmarking (gradient, NMS, LSD timing)
- **Bazel target:** `@bsds500//:all`

### York Urban Line Segment Database

102 images (640×480) with manually annotated line segments. Primary dataset for parameter optimization and accuracy evaluation.

- **Source:** [Elder Lab, York University](https://www.elderlab.yorku.ca/resources/) (Denis, Elder & Estrada, ECCV 2008)
- **Images:** 102 urban outdoor scenes
- **Ground truth:** 12,122 annotated line segments

**Setup:**

```bash
./tools/scripts/setup_york_urban.sh
```

This downloads the dataset (~30 MB), extracts images to `resources/datasets/YorkUrban/images/`, and converts `.mat` annotations to `resources/datasets/ground_truth/york_urban_gt.csv`.

The script checks the server's certificate. If the check fails, download the archive
in a browser and pass it in:

```bash
./tools/scripts/setup_york_urban.sh --file /path/to/YorkUrbanDB.zip
```

#### Every line of York Urban

York Urban marks only the main lines of buildings and rooms. Cho, Yuille and Lee marked
every line in the same photos for their detector Linelet, 69,021 of them. This annotation
serves to search the detector presets, because an incomplete one counts lines a
detector rightly finds as errors.

- **Source:** [github.com/NamgyuCho/Linelet-code-and-YorkUrban-LineSegment-DB](https://github.com/NamgyuCho/Linelet-code-and-YorkUrban-LineSegment-DB) (Cho, Yuille & Lee, TPAMI 2018)
- **License:** none stated. Never commit the data or files converted from it.

```bash
./tools/scripts/setup_york_urban_lines.sh

# With an archive downloaded by hand
./tools/scripts/setup_york_urban_lines.sh --file /path/to/YorkUrban-LineSegment.zip
```

This downloads 97 MB with the photos in it and writes three files to
`resources/datasets/ground_truth/`: `york_urban_lines_gt.csv` with all photos, and
`york_urban_lines_train_gt.csv` and `york_urban_lines_test_gt.csv` with the two halves
of York Urban's own split. Presets are searched on the first half and tested on the
second.

### Wireframe Dataset

Large-scale wireframe annotation dataset for structural understanding.

- **Source:** [github.com/huangkuns/wireframe](https://github.com/huangkuns/wireframe) (Huang et al., CVPR 2018)
- **Images:** 5,462 images (462 test + 5,000 train)
- **Ground truth:** 34,287 annotated line segments

**Setup:**

```bash
# Test split only (462 images, recommended for evaluation)
./tools/scripts/setup_wireframe.sh

# Or specific split
./tools/scripts/setup_wireframe.sh --split test    # 462 images
./tools/scripts/setup_wireframe.sh --split train   # 5,000 images
./tools/scripts/setup_wireframe.sh --split all     # 5,462 images

# Manual download fallback (if auto-download fails)
./tools/scripts/setup_wireframe.sh --file /path/to/wireframe.tar.gz
```

### Middlebury Stereo (MDB)

Multi-resolution stereo pairs for stereo evaluation.

- **Source:** [Middlebury Stereo Evaluation](https://vision.middlebury.edu/stereo/)
- **Resolutions:** Quarter (Q), Half (H), Full (F)
- **Content:** 30 scenes with a left image, a right image and the calibration each,
  and the ground truth disparity of the 15 training scenes
- **Setup:** `./tools/scripts/setup_mdb_dataset.sh` (Q ~45 MB, H ~165 MB, F ~560 MB)

### HPatches (Homography Patches Benchmark)

Standard benchmark for local feature descriptor and matcher evaluation.

- **Source:** [github.com/hpatches/hpatches-dataset](https://github.com/hpatches/hpatches-dataset) (Balntas et al., CVPR 2017)
- **Sequences:** 116 (57 illumination + 59 viewpoint changes)
- **Content:** 6 images and 5 ground-truth homographies per sequence
- **Use:** LBD descriptor matching benchmark, parameter sweep
- **Bazel target:** `//resources/datasets:hpatches`

**Setup:**

```bash
./tools/scripts/setup_hpatches.sh
```

This downloads all 116 sequences (~1.6 GB) to `resources/datasets/HPatches/`.

### Noise Test Images

Synthetic images with controlled Gaussian noise levels (σ = 10, 20, 30, 40, 50) for noise robustness evaluation:

```
noise/
├── bike.png               # Clean
├── bike_noise10.png       # σ=10
├── bike_noise20.png       # σ=20
├── ...
├── circle.png             # Clean
├── circle_noise10.png     # σ=10
├── ...
├── im0_gray.png           # Clean stereo pair
└── im0_noise_gray.png     # Noisy stereo pair
```

These files are not part of the repository and have no download. `bazel run //examples/imgproc:test_imgproc_noise -- <image>`
writes the noisy versions of any image to `results/noise/`.

### ETH3D Multi-View Stereo Benchmark

High-resolution calibrated multi-view image sets with ground-truth point clouds for evaluating 3D line reconstruction.

- **Source:** [eth3d.net](https://www.eth3d.net/) (Schops et al., CVPR 2017)
- **Archives:** `.7z` format hosted at `https://www.eth3d.net/data/`
- **License:** CC BY-NC-SA 4.0, for non-commercial use only. The script says so before
  it downloads. Never commit the data or files converted from it.
- **Default scenes:** `courtyard`, `delivery_area`, `electro`
- **Content:** Undistorted photos, COLMAP camera parameters, converted `cameras.json`,
  and with `--depth` the laser-scanned depth of each photo
- **Bazel target:** `//resources/datasets:eth3d`

**Setup:**

```bash
./tools/scripts/setup_eth3d.sh
```

This downloads the selected scenes (`.7z` archives), extracts them to
`resources/datasets/ETH3D/<scene>/`, and converts the COLMAP camera files to
`cameras.json` format used by the reconstruction pipeline.

The target holds each scene's `images/` only. The performance benchmark
(`//evaluation/performance:eval_performance`) reads them as its `ETH3D` data
set when they are there, and runs without them otherwise.

```
ETH3D/
└── <scene>/
    ├── images/                         # Undistorted photos
    ├── dslr_calibration_undistorted/   # COLMAP model as text files
    ├── depth/                          # With --depth: one .npy per photo
    └── cameras.json                    # Cameras, poses, and photos that see the same points
```

A depth map holds, in meters and at a quarter of the photo's size, the distance
along the viewing axis, and `NaN` where the scanner saw nothing. `cameras.json`
follows the original data: the corner of the first pixel is at 0, while the
detectors put its center there.

**Options:**

```bash
# Download specific scenes
./tools/scripts/setup_eth3d.sh --scenes courtyard,facade,terrace

# With depth, for matching photos of scenes with depth (training scenes only)
./tools/scripts/setup_eth3d.sh --scenes pipes --depth
```

### Hypersim Synthetic Indoor Scenes

Photorealistic synthetic indoor dataset with known camera intrinsics, depth maps, and surface normals for evaluating 3D reconstruction without ground-truth depth uncertainty.

- **Source:** [github.com/apple/ml-hypersim](https://github.com/apple/ml-hypersim) (Roberts et al., ICCV 2021)
- **Content:** Tone-mapped RGB images, depth maps (`.npy`), per-frame `cameras.json`
- **Default scenes:** `ai_001_001`, `ai_001_002`

**Setup:**

```bash
./tools/scripts/setup_hypersim.sh
```

This selectively extracts images and camera metadata from the large scene ZIP
archives using HTTP range requests (avoids downloading multi-GB full archives),
outputting to `resources/datasets/Hypersim/<scene>/`.

```
Hypersim/
└── <scene>/
    ├── images/          # RGB tone-mapped images
    ├── depth/           # Depth maps (.npy)
    └── cameras.json     # Per-frame camera parameters
```

**Options:**

```bash
# Download specific scenes
./tools/scripts/setup_hypersim.sh --scenes ai_001_001,ai_002_001

# Limit frames per scene
./tools/scripts/setup_hypersim.sh --max-frames 10
```

## Ground Truth Format

All ground truth files use a unified CSV format compatible with `GroundTruthLoader`:

```csv
image_name,x1,y1,x2,y2
photo.jpg,50.89,20.23,299.47,20.23
photo.jpg,299.47,20.23,209.71,160.07
```

| Column | Type | Description |
|--------|------|-------------|
| `image_name` | string | Source image filename (basename only) |
| `x1`, `y1` | float | Start point coordinates (pixels, sub-pixel precision) |
| `x2`, `y2` | float | End point coordinates (pixels, sub-pixel precision) |

Multiple segments per image are represented as multiple rows with the same `image_name`.

The center of the first pixel lies at (0, 0), as the detectors count. The York Urban
annotations put it at (1, 1), those of every York Urban line at (0.7, 0.7) and those of
Wireframe at (0.5, 0.5), so
`tools/scripts/convert_ground_truth.py` moves them. Run a setup script again to write
its CSV file anew with the current converter; it does not download the images twice.

The legacy `.txt` format uses the same columns without a header row and without the `image_name` column (one file per image).

### Using Ground Truth in C++

```cpp
#include <algorithm/ground_truth.hpp>

// Load from CSV
auto entries = lsfm::GroundTruthLoader::load_csv("york_urban_gt.csv");

// Each entry: { image_name, vector<LineSegment<double>> }
for (const auto& entry : entries) {
    std::cout << entry.image_name << ": "
              << entry.segments.size() << " segments\n";
}
```

### Using Ground Truth in Python

```python
import le_algorithm as alg

entries = alg.GroundTruthLoader.load_csv("york_urban_gt.csv")
for entry in entries:
    print(f"{entry.image_name}: {len(entry.segments)} segments")
```

## Presets

Optimized detector parameter presets in `presets/lsd_presets.json`. The
parameters and ranges that the preset optimizer and the analyzer's parameter
search try are in `presets/lsd_search_spaces.json`.

### What Are Presets?

Presets are pre-computed optimal parameter configurations for all 9 LSD detectors and for the 15 `LSD EL` variants of the Line Analyzer (`"LsdEL SUSAN"`, `"LsdEL PCLG"`, ...), generated by running automated parameter search over ground truth datasets. Each detector has three profiles:

| Profile | Optimization Target | Description |
|---------|---------------------|-------------|
| **Fast** | Precision | Fewer but more accurate detections, at least half of what "balanced" finds |
| **Balanced** | F1 score | Best trade-off between precision and recall with at most 400 lines per photo of 640 x 480 px |
| **Accurate** | Recall | Most of the lines, with at least three quarters of the precision of "balanced" |

The scores compare lengths, on photos in which every line is marked: precision is the
share of the detected length that lies on a marked line, recall the share of the marked
length that is detected.

### Preset File Structure

```json
{
  "metadata": {
    "ground_truth_files": ["resources/datasets/ground_truth/york_urban_lines_train_gt.csv"],
    "num_images": 51,
    "num_gt_segments": 32549,
    "num_samples": 500,
    "measure": "coverage",
    "seed": 42,
    "max_lines": 400.0,
    "min_recall_share": 0.5,
    "min_precision_share": 0.75
  },
  "detectors": {
    "LsdCC": {
      "fast":     { "params": { ... }, "score": 0.935, ... },
      "balanced": { "params": { ... }, "score": 0.692, ... },
      "accurate": { "params": { ... }, "score": 0.817, ... }
    },
    ...
  }
}
```

### Generating New Presets

Use the preset optimization tool to generate presets for your own datasets:

```bash
# Generate the shipped presets
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --measure coverage --max-lines 400 \
    --output $PWD/resources/presets/lsd_presets.json \
    --samples 500 --jobs 4

# Optimize specific detectors only
bazel run -c opt //evaluation/python:optimize_presets -- \
    --ground-truth $PWD/resources/datasets/ground_truth/york_urban_lines_train_gt.csv \
    --image-dir $PWD/resources/datasets/YorkUrban/images \
    --measure coverage --max-lines 400 \
    --detectors LsdCC LsdFGioi LsdEDLZ \
    --samples 100
```

`--measure coverage` needs ground truth that marks every line. Leave it out for an
annotation of the main lines only; the presets then find less.

## Adding New Datasets

To add a new image dataset for evaluation:

1. **Place images** in `resources/datasets/<DatasetName>/images/`

2. **Create ground truth annotations** in CSV format:

   ```csv
   image_name,x1,y1,x2,y2
   img001.jpg,10.0,20.0,100.0,20.0
   img001.jpg,50.0,10.0,50.0,90.0
   ```

   The center of the first pixel lies at 0, as the detectors count.

3. **Convert existing annotations** (York Urban `.mat` or Wireframe `.pkl` and
   `.json` files, whose coordinates the converter moves to that convention):

   ```bash
   python tools/scripts/convert_ground_truth.py \
       --dataset <york_urban|york_urban_lines|wireframe> \
       --input-dir /path/to/annotations \
       --image-dir /path/to/images \
       --output resources/datasets/ground_truth/my_dataset_gt.csv
   ```

4. **Add a Bazel filegroup** in `resources/datasets/BUILD.bazel`:

   ```python
   filegroup(
       name = "my_dataset",
       srcs = glob(["MyDataset/images/*.{jpg,png}"]),
       visibility = ["//visibility:public"],
   )
   ```

5. **Run preset optimization** on the new dataset (optional):

   ```bash
   bazel run -c opt //evaluation/python:optimize_presets -- \
       --ground-truth $PWD/resources/datasets/ground_truth/my_dataset_gt.csv \
       --image-dir $PWD/resources/datasets/MyDataset/images
   ```

### Where to Get More Data

| Dataset | Images | Description | URL |
|---------|--------|-------------|-----|
| York Urban | 102 | Urban scenes with line annotations | [elderlab.yorku.ca](https://www.elderlab.yorku.ca/resources/) |
| Wireframe | 5,462 | Indoor/outdoor wireframe annotations | [github.com/huangkuns/wireframe](https://github.com/huangkuns/wireframe) |
| BSDS500 | 500 | Natural images with segmentation | [github.com/BIDS/BSDS500](https://github.com/BIDS/BSDS500) |
| HPatches | 116 seq | Homography patches for descriptor evaluation | [github.com/hpatches/hpatches-dataset](https://github.com/hpatches/hpatches-dataset) |
| Middlebury | varies | Stereo pairs with depth ground truth | [vision.middlebury.edu/stereo](https://vision.middlebury.edu/stereo/) |
| ETH3D | varies | High-res multi-view stereo | [eth3d.net](https://www.eth3d.net/) |
| Hypersim | 461 scenes | Synthetic indoor RGB + depth | [github.com/apple/ml-hypersim](https://github.com/apple/ml-hypersim) |
| ScanNet | 1,513 scenes | Indoor RGB-D scans | [scannet.org](http://www.scannet.org/) |
| Holicity | 6,500 | City-scale holistic 3D structure | [holicity.io](https://holicity.io/) |

## Bazel Targets

| Target | Contents |
|--------|----------|
| `//resources:windmill` | Default test image |
| `//resources:office` | Office photo |
| `//resources:synthetic_simple` | Synthetic test image |
| `//resources:synthetic_challenge` | Challenge test image |
| `//resources:synthetic_simple_gt`, `:synthetic_challenge_gt` | Their line segments |
| `//resources:presets` | Detector parameter presets JSON |
| `//resources:search_spaces` | Parameters and ranges a parameter search tries |
| `@bsds500//:all` | BSDS500 (auto-downloaded) |
| `//resources/datasets:york_urban` | York Urban images |
| `//resources/datasets:wireframe` | Wireframe images |
| `//resources/datasets:hpatches` | HPatches sequences (setup script required) |
| `//resources/datasets:mdb_q` / `:mdb_h` / `:mdb_f` | Middlebury stereo |
| `//resources/datasets:ground_truth` | All GT CSV/TXT files |
| `//resources/datasets:noise` | Noise test images |
| `//resources/datasets:all` | All datasets combined |

## See Also

- [Algorithm Library](../libs/algorithm/README.md) — `GroundTruthLoader`, `AccuracyMeasure`, `ParamOptimizer`
- [Evaluation](../evaluation/README.md) — Performance benchmarks using these datasets
- [Examples](../examples/README.md) — Standalone programs using test images
- [Jupyter Tutorials](../examples/notebooks/) — Interactive Python tutorials
