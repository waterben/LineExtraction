# lsfm

The Python package of LineExtraction. It re-exports the C++ bindings under one
name and adds four parts written in Python:

| Part | What it is for |
|------|----------------|
| [`lsfm.reconstruction`](#lsfmreconstruction) | 3D line segments from a calibrated stereo pair |
| [`lsfm.synthetic`](#lsfmsynthetic) | Rendered scenes with known 3D lines, and metrics against them |
| [`lsfm.data`](#lsfmdata) | Paths of the test images and datasets |
| [`lsfm.notebook`](#lsfmnotebook) | Helpers for Jupyter notebooks |

## Import

```python
import numpy as np
from lsfm import le_geometry, le_lsd

img = np.zeros((200, 200), dtype=np.uint8)
img[40:160, 40:160] = 255

det = le_lsd.LsdCC()
det.detect(img)
print(len(det.line_segments()), "segments")
print(le_geometry.LineSegment_f64.from_endpoints(0, 0, 3, 4).length)
```

`lsfm` re-exports these extensions, each loaded on first access:
[`le_algorithm`](../../libs/algorithm/python/README.md),
[`le_edge`](../../libs/edge/python/README.md),
[`le_eval`](../../libs/eval/python/README.md),
[`le_geometry`](../../libs/geometry/python/README.md),
[`le_imgproc`](../../libs/imgproc/python/README.md),
[`le_lfd`](../../libs/lfd/python/README.md) and
[`le_lsd`](../../libs/lsd/python/README.md). `import le_lsd` gets the same
module. The extensions that wrap third-party code under other licenses
(`le_lsd_contrib`, `le_lsd_susan`, `le_imgproc_contrib`) are not re-exported:
import them by their own names.

### From a checkout

```bash
python3 -m tools.ci.targets run bindings-env
PYTHONPATH=$PWD/python uv run python my_script.py
```

`bindings-env` builds the extensions and makes them importable from the
`.venv`. It does not add `lsfm`, which is used from its sources: put `python/`
on `PYTHONPATH`. The repository's pytest runs have it there already, and a
notebook adds it in its [first cell](#lsfmnotebook).

### From the wheel

```bash
bazel build --config=release //python:lsfm_wheel
pip install bazel-bin/python/lsfm-*.whl
```

The wheel holds the seven extensions above and the whole `lsfm` package,
`lsfm.synthetic` and `lsfm.notebook` included. It installs NumPy and Pillow.
The third-party extensions and the web
[Line Analyzer](../lsfm_analyzer/README.md) are wheels of their own, and
Matplotlib and the Rerun SDK, which some helpers use, are not installed with
it. Requirements and the other wheels are in
[Python Wheel Package](../../docs/BAZEL.md#python-wheel-package).

## `lsfm.synthetic`

Builds a scene from boxes and pyramids, views it with a camera rig and renders
it, so that the 3D lines and their projections are known. The names in the table
import from `lsfm.synthetic`, except those of `rerun_viz`.

| Module | Contents |
|--------|----------|
| `primitives` | `Box3D`, `Pyramid3D`, the `Primitive` protocol |
| `scene` | `Scene` places primitives and merges shared edges; `build_church_scene` |
| `camera_rig` | `CameraRig.orbital`, `.linear`, `.from_poses`; `make_stereo_camera` |
| `ground_truth` | `SceneGroundTruth`: projected segments per view, their 3D lines and the correspondences between views, optionally with occlusion |
| `renderer` | `render_wireframe`, `render_textured` and their `render_all_*` forms |
| `oracle` | `assign_detected_to_gt`, `oracle_match`, `oracle_tracks`: matches taken from the ground truth |
| `evaluation` | `evaluate_detection`, `evaluate_matching`, `evaluate_reconstruction`, `evaluation_summary`; on plain arrays also `evaluate_junctions`, `annotated_junctions`, `line_correspondences`, `evaluate_ranked_matches` |
| `depth_transfer` | `transfer_segments`: where the segments of one image lie in another, from two `DepthView`s |
| `conversions` | `segments_to_array`, `segments3d_to_array`, `build_line_segments_3d` |
| `rerun_viz` | `log_*` functions and `reconstruction_blueprint` for [Rerun](../../docs/RERUN.md) |

From rendering to the error of the 3D lines, with the matches taken from the
ground truth in place of a matcher:

```python
import numpy as np
from PIL import Image

from lsfm import le_geometry, le_lsd
from lsfm.synthetic import (
    CameraRig,
    SceneGroundTruth,
    build_church_scene,
    evaluate_detection,
    evaluate_reconstruction,
    make_stereo_camera,
    oracle_match,
    render_textured,
)

scene = build_church_scene()
orbit = CameraRig.orbital(
    n_cameras=8,
    target=tuple(scene.center()),
    radius=12.0,
    height=3.0,
    focal_length=800.0,
    image_width=960,
    image_height=720,
)
cam = orbit.cameras[1]
rig = CameraRig([cam, make_stereo_camera(cam, baseline=1.0)])
gt = SceneGroundTruth(scene, rig, occlusion=True)

images, detected = [], []
for view in range(len(rig)):
    # draw_edges=False: the lines to find are not painted into the image
    rgb = render_textured(scene, gt, view, draw_edges=False)
    images.append(np.array(Image.fromarray(rgb).convert("L")))
    det = le_lsd.LsdCC()
    det.detect(images[view])
    detected.append(
        [
            le_geometry.LineSegment_f64.from_endpoints(*s.end_points())
            for s in det.line_segments()
            if s.length > 25  # the textures have short edges of their own
        ]
    )
    print(evaluate_detection(detected[view], gt.segments_2d(view)))

matches = oracle_match(detected, gt, 0, 1)
stereo = le_geometry.Stereo_f64(*rig.camera_pair(0, 1))
lines_3d = stereo.triangulate_segments(
    [detected[0][i] for i, _ in matches],
    [detected[1][j] for _, j in matches],
)
print(evaluate_reconstruction(lines_3d, gt.gt_lines_3d))
```

The notebook
[`demo_3d_recon_synthetic`](../../examples/notebooks/demo_3d_recon_synthetic.ipynb)
goes further, to several views.

## `lsfm.reconstruction`

`reconstruct_lines_stereo(img_left, img_right, cam_left, cam_right, config)`
takes two grayscale `uint8` images and two `le_geometry.Camera_f64`. It detects
with `LsdCC`, describes with LBD, matches, triangulates, drops lines that
project too far from their left segment, on request checks each line against
its neighbors, and merges colinear ones. Continuing
the example above:

```python
from lsfm.reconstruction import StereoConfig, reconstruct_lines_stereo

config = StereoConfig(merge_enabled=False)
result = reconstruct_lines_stereo(*images, *rig.camera_pair(0, 1), config)
print(result.n_lines_3d, "lines from", len(result.matches), "matches")
print(evaluate_reconstruction(result.segments_3d, gt.gt_lines_3d))
```

`StereoConfig` fields:

| Field | Default | Meaning |
|-------|---------|---------|
| `min_length` | 25.0 | Segments no longer than this, in pixels, are dropped |
| `ratio_threshold` | 0.75 | Ratio test: a match is kept if its descriptor distance is at most this share of the second best one; 1.0 keeps all ([report](../../docs/results/reconstruction-benchmark.md#the-ratio-test)) |
| `cross_check` | `True` | Keep a match only if its left line is also the closest candidate of its right line, so no right line is matched twice ([report](../../docs/results/reconstruction-benchmark.md#the-cross-check)) |
| `use_stereo_filter` | `True` | Restrict matching with `StereoLineFilter`, for a rectified pair; it rejects a negative disparity |
| `stereo_max_distance` | 10000.0 | Filter: largest disparity of the segment midpoints in pixels |
| `stereo_angle_threshold` | 30.0 | Filter: largest angle between the segments in degrees |
| `stereo_min_overlap` | 0.3 | Filter: least overlap in y, as a ratio |
| `use_rotation_filter` | `True` | Reject matches that `GlobalRotationFilter` rejects |
| `triangulation_method` | `"midpoint"` | `"midpoint"`, `"plane"` or `"opencv"`: `Stereo_f64`, `StereoPlane_f64` or `StereoCV_f64`. `"midpoint"` and `"opencv"` need a rectified pair; for any other take `"plane"` and set `use_stereo_filter=False` |
| `max_reproj_error` | 10.0 | Largest distance in pixels between the midpoints of the left segment and of the reprojected line |
| `neighbor_check` | `False` | Drop a 3D line whose depth none of its neighbors in the left image shares ([report](../../docs/results/reconstruction-benchmark.md#the-neighbor-check)) |
| `neighbor_count` | 4 | Neighbor check: how many of the nearest left segments are a line's neighbors |
| `neighbor_tolerance` | 0.05 | Neighbor check: largest share by which two depths may differ and still agree |
| `merge_enabled` | `True` | Merge 3D segments on one line, whatever the gap along it |
| `merge_angle_threshold` | 5.0 | Largest angle in degrees for a merge |
| `merge_distance_threshold` | 1.0 | Largest gap across the line for a merge, in the unit of the camera baseline |

The merge distance depends on the scale: 1.0 is 1 mm with a Middlebury
calibration and a large gap in the church scene, which is only a few units
wide.

The `StereoResult` holds:

- `segments_3d` and `n_lines_3d`, the lines after filtering and merging
- `segments_left` and `segments_right`, the 2D segments that passed `min_length`
- `matches`, shape `(M, 2)`, indices into those two lists
- `reproj_errors`, one per match, before lines are dropped or merged
- `timings` in seconds per step, and the `config` used

For a Middlebury pair, `TestImages.stereo_pair` and `stereo_camera_pair` below
give the image paths and the cameras. The notebook
[`demo_stereo_reconstruction`](../../examples/notebooks/demo_stereo_reconstruction.ipynb)
shows the steps one by one. How lines of two pictures become 3D lines, and where
that fails, is in
[Matching lines of two pictures and 3D lines](../../docs/concepts/stereo-lines.md).

## `lsfm.data`

`TestImages` turns a name into a path:

```python
import numpy as np
from PIL import Image

from lsfm.data import TestImages

images = TestImages()
img = np.array(Image.open(images.windmill()).convert("L"))
print(img.shape)
print(images.get("circle.png").name)
```

It searches `resources/` and `resources/datasets/` below the current directory
and up to three levels above it, so run from within the checkout, at most three
directories below its root. In a `bazel test` it also searches the runfiles,
so name the images in the target's `data`. A wheel does not carry any image.

These images are in the repository: `windmill()`, `office()`, `step_line()`,
`synthetic_simple()`, `synthetic_challenge()` and, through `get()`,
`circle.png`.

The datasets are not. Each has its own [terms](../../docs/LICENSES.md#datasets),
and [Resources](../../resources/README.md#datasets) describes them:

| Methods | Get the data with |
|---------|-------------------|
| `stereo_scenes`, `stereo_pair`, `stereo_calibration`, `stereo_camera_pair` (Middlebury, resolution `"H"` unless given) | `./tools/scripts/setup_mdb_dataset.sh` |
| `york_urban` | `./tools/scripts/setup_york_urban.sh` |
| `wireframe` | `./tools/scripts/setup_wireframe.sh` |
| `ground_truth_csv` | the York Urban and Wireframe scripts, which write the CSV files |
| `hpatches_sequences`, `hpatches_pair` | `./tools/scripts/setup_hpatches.sh` |
| `eth3d_scenes`, `eth3d_scene` | `./tools/scripts/setup_eth3d.sh` |
| `noise`, `noise_images` | no download, see [Noise Test Images](../../resources/README.md#noise-test-images) |
| `bsds500` | no setup script; copy the images to `resources/datasets/BSDS500/`, in `train/`, `test/` and `val/`, and give `split` then. Bazel's own download serves the C++ programs; `TestImages` does not find it |

A method that returns one file raises `FileNotFoundError` where it is missing.
One that lists files or scenes gives nothing.

`parse_middlebury_calibration(text)` reads the content of any Middlebury
`calib.txt`: the values by name, and `focal_x`, `focal_y`, `offset_x` and
`offset_y` of `cam0`.

## `lsfm.notebook`

| Function | What it does |
|----------|--------------|
| `find_workspace_root(start=None)` | The nearest directory with `MODULE.bazel`, from `start` or the current directory up |
| `setup_sys_path(workspace)` | Puts `python/` and the `bazel-bin/libs/*/python` directories on `sys.path` |
| `setup_notebook(start=None)` | Both, and returns the root |
| `show_images(images, titles, cmap="gray", figsize=None)` | Shows images side by side with Matplotlib; give color images as RGB |

In a checkout, `python3 -m tools.ci.targets run bindings-env` makes `lsfm` and
the extensions importable from the `.venv`, so a notebook on that kernel imports
them by name. `setup_sys_path` and `setup_notebook` are for a kernel outside that
environment, which has to have `python/` on its path already.

```python
import numpy as np
from PIL import Image

from lsfm.data import TestImages
from lsfm.notebook import show_images

gray = np.array(Image.open(TestImages().windmill()).convert("L"))
show_images([gray, 255 - gray], ["windmill", "inverted"])
```

With the wheel installed, `setup_notebook()` is not needed either. Setting up Jupyter is in [Jupyter Notebooks](../../docs/JUPYTER.md).
