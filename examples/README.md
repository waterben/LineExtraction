# LineExtraction Examples

Demonstration programs showcasing the capabilities of the LineExtraction library. Each subdirectory focuses on a specific library module and contains standalone example binaries.

## Directory Structure

| Directory | Library | Description |
|-----------|---------|-------------|
| [edge/](edge/) | `libs/edge` | Edge detection, NMS, zero-crossing, and edge linking |
| [geometry/](geometry/) | `libs/geometry` | Geometric primitives, camera models, stereo vision |
| [imgproc/](imgproc/) | `libs/imgproc` | Gradient operators, FFT, steerable filters, pyramids |
| [lfd/](lfd/) | `libs/lfd` | Line feature descriptor matching (stereo, video, motion) |
| [lsd/](lsd/) | `libs/lsd` | Line Segment Detection algorithm variants |
| [other/](other/) | — | Miscellaneous demos (Hough transform, **Rerun C++ demo**, Rerun Python demo) |
| [qt/](qt/) | — | Qt-based visualization (currently empty) |
| [thesis/](thesis/) | `libs/eval` | Figure generation for thesis chapters |
| [web_app/](web_app/) | `python/lsfm_analyzer` | A web app of its own made of the Line Analyzer's parts |
| [tests/](tests/) | — | Test that runs the examples |
| [notebooks/](notebooks/) | all | **Jupyter tutorial series and interactive demos** (Python) |

## Building

### Bazel (Recommended)

```bash
# Build all examples
bazel build //examples/...

# Build a specific category
bazel build //examples/edge:all
bazel build //examples/lsd:all

# Run a specific example
bazel run //examples/lsd:lsd
bazel run //examples/edge:edge_test
```

## Usage

Most examples accept an optional image path as command-line argument. Without arguments, the built-in test image (`windmill.jpg`) is used:

```bash
bazel run //examples/edge:nms_test              # default test image
bazel run //examples/edge:nms_test -- image.jpg # custom image
```

A relative path means the directory you call `bazel run` from, for images and for results.

### Windows

OpenCV is built without a window system by default. The examples then save each image to
`results/<program>/<window>.png` and end by themselves. On Linux, `--config=gtk` (needs `libgtk-3-dev`)
builds them with windows:

```bash
bazel run --config=gtk //examples/edge:nms_test
```

In your own example, use `showImage()` and `waitForKey()` from `utility/show_image.hpp` instead of
`cv::imshow()` and `cv::waitKey()` to get the same behavior, and add the example to
[`tests/`](tests/test_run_examples.py).

### Test Images

Test images are resolved via the `TestImages` utility:

```cpp
#include <utility/test_images.hpp>

int main(int argc, char** argv) {
    lsfm::TestImages::init(argv[0]);
    std::string file = argc >= 2 ? argv[1] : lsfm::TestImages::windmill();
}
```

## Project Layout

Each example subdirectory follows the same layout:

```
<category>/
  BUILD.bazel       # Bazel build targets
  README.md         # Documentation
  src/              # Source files (.cpp)
```

## Jupyter Notebooks (Python Tutorials)

The [`notebooks/`](notebooks/) directory contains interactive Jupyter Notebooks — the recommended way to learn the Python bindings and get started with the library.

### Tutorial Series (Recommended Learning Path)

Work through the tutorials in order for a structured introduction:

| # | Notebook | Description |
|---|----------|-------------|
| 0 | [`intro_cv_primer.ipynb`](notebooks/intro_cv_primer.ipynb) | **Computer Vision Primer** — CV basics with pure NumPy/Matplotlib (no library dependencies). Ideal prerequisite for newcomers. |
| 1 | [`tutorial_1_fundamentals.ipynb`](notebooks/tutorial_1_fundamentals.ipynb) | **Library Fundamentals** — Gradient filters, geometry primitives, drawing, ValueManager, test images. |
| 2 | [`tutorial_2_pipelines.ipynb`](notebooks/tutorial_2_pipelines.ipynb) | **Edge & Line Detection Pipelines** — Full pipeline: edge sources, NMS, ESD, all 9 LSD detectors, optimization, noise robustness. |
| 3 | [`tutorial_3_evaluation.ipynb`](notebooks/tutorial_3_evaluation.ipynb) | **Performance Evaluation** — Benchmarking framework: data providers, custom tasks, result analysis, full benchmarks, and precision and recall against ground truth with the web Line Analyzer's views. |

### Additional Notebooks

| Notebook | Description |
|----------|-------------|
| [`intro_line_extraction_overview.ipynb`](notebooks/intro_line_extraction_overview.ipynb) | **API Reference Guide** — Compact tour of all Python modules with visualizations and performance comparisons. |
| [`demo_pytorch_esd.ipynb`](notebooks/demo_pytorch_esd.ipynb) | **PyTorch Integration** — Object segmentation (SAM/YOLO) combined with ESD line extraction. |
| [`demo_rerun_lsd.ipynb`](notebooks/demo_rerun_lsd.ipynb) | **Rerun LSD Visualization** — Interactive line segment visualization with inline [Rerun.io](https://rerun.io/) viewer widget. |
| [`demo_stereo_reconstruction.ipynb`](notebooks/demo_stereo_reconstruction.ipynb) | **Stereo Line Reconstruction** — 3D lines from a stereo pair, step by step, and the same pair in the web Line Analyzer's matching and 3D views. |
| [`demo_line_features.ipynb`](notebooks/demo_line_features.ipynb) | **Line Feature Demo** — LBD descriptor matching (float + OpenCV binary), cross-check & ratio test filtering, runtime comparison, interactive [Rerun.io](https://rerun.io/) visualization. |
| [`demo_whats_new.ipynb`](notebooks/demo_whats_new.ipynb) | **What Is New** — matching two views by the line graph, scores by shared length, the test of lines against chance and the color gradient, each on an example with a known answer. |
| [`demo_web_line_analyzer.ipynb`](notebooks/demo_web_line_analyzer.ipynb) | **Web Line Analyzer** — the [`lsfm_analyzer`](../python/lsfm_analyzer/README.md) widget to detect, tune and inspect lines in a cell, with the result in Python, and its server and HTML element. |
| [`demo_web_line_analyzer_parts.ipynb`](notebooks/demo_web_line_analyzer_parts.ipynb) | **A workflow of your own** — single parts of the web Line Analyzer beside the optimizer alone, with the table, the detector's settings and the evaluation against ground truth. |

### Running Notebooks

```bash
# Prerequisites: build the Python bindings and make them importable
python3 -m tools.ci.targets run bindings-env

# Option A: Open in VS Code (recommended)
# Just open the .ipynb file and select the .venv kernel

# Option B: JupyterLab
source .venv/bin/activate
jupyter lab examples/notebooks/
```

See [`docs/JUPYTER.md`](../docs/JUPYTER.md) for detailed setup instructions.

## See Also

- [Evaluation](../evaluation/README.md) — Performance benchmarks and precision evaluations
- [Apps](../apps/README.md) — Interactive applications (Line Analyzer)
- [Main README](../README.md) — Project overview and setup
