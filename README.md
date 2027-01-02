# Line Extraction Tool Library

A comprehensive C++ library for line detection and analysis in digital images, featuring multiple algorithms and evaluation tools.

## Project Structure

- **`libs/`** - Core library components:
  - [`edge/`](libs/edge/README.md) - Edge detection algorithms (NMS, gradient computation, edge drawing)
  - [`geometry/`](libs/geometry/README.md) - Geometric primitives and transformations
  - [`imgproc/`](libs/imgproc/README.md) - Image processing utilities and filters
  - [`lfd/`](libs/lfd/README.md) - Line Feature Detector implementation
  - [`lsd/`](libs/lsd/README.md) - Line Segment Detector implementation
  - [`utility/`](libs/utility/README.md) - Common utilities (option managers, data structures)
  - [`eval/`](libs/eval/README.md) - Evaluation framework with test image support
  - [`algorithm/`](libs/algorithm/README.md) - Post-processing, accuracy evaluation, parameter optimization
  - [`gpu/`](libs/gpu/README.md) - The runtime switch between the CPU and CUDA: backend policy and calibration ([spec](openspec/specs/gpu-backend-policy/spec.md))

- **[`resources/`](resources/README.md)** - Data resources:
  - [`datasets/`](resources/README.md#datasets) - Image datasets (BSDS500, York Urban, Wireframe, MDB, noise)
  - [`presets/`](resources/README.md#presets) - Optimized detector parameter presets
  - [`ground_truth/`](resources/README.md#ground-truth-format) - CSV ground truth annotations

- **`apps/`** - [Applications](apps/README.md):
  - [`line_analyzer/`](apps/line_analyzer/README.md) - Qt-based interactive GUI for line analysis (legacy, GPL)

- **`python/`** - Python packages on top of the bindings:
  - [`lsfm/`](python/lsfm/README.md) - The bindings under one name, stereo reconstruction, synthetic scenes and notebook helpers
  - [`lsfm_analyzer/`](python/lsfm_analyzer/README.md) - The web Line Analyzer

- **`examples/`** - [Usage examples](examples/README.md) demonstrating library functionality:
  - [`edge/`](examples/edge/README.md) - Edge detection, NMS, zero-crossing, edge linking
  - [`geometry/`](examples/geometry/README.md) - Geometric primitives, cameras, stereo vision
  - [`imgproc/`](examples/imgproc/README.md) - Gradient operators, FFT, steerable filters, pyramids
  - [`lfd/`](examples/lfd/README.md) - Line feature descriptor matching (stereo, video, motion)
  - [`lsd/`](examples/lsd/README.md) - Line Segment Detection algorithm variants
  - [`thesis/`](examples/thesis/) - Thesis figure generation
  - [`other/`](examples/other/README.md) - Miscellaneous demos (Hough transform)
  - [`web_app/`](examples/web_app/README.md) - A web app of your own from the Line Analyzer's parts
  - [`notebooks/`](examples/notebooks/) - **Jupyter tutorials** for Python onboarding (see [below](#jupyter-tutorials))

- **`evaluation/`** - [Performance evaluation](evaluation/README.md) and thesis benchmarks:
  - [`performance/`](evaluation/performance/README.md) - Computational benchmarks (gradient, NMS, LSD, GPU)
  - [`changes/`](evaluation/changes/README.md) - Programs behind the before and after values in the reports
  - [`thesis/`](evaluation/thesis/) - Precision evaluations (gradient accuracy, noise robustness, SPE)
  - [`python/`](evaluation/python/README.md) - Python tools for result analysis (charts, CSV tables)

- **`third-party/`** - [Third-party libraries](third-party/README.md) (QCustomPlot, external LSD implementations)
- **`tools/`** - Build tools, scripts, and toolchains
- **`containers/`**, **`.devcontainer/`** - the development image and container ([setup](docs/development/local-setup.md))

## Quick Start

### Development Environment Setup

| Environment | Best For | Guide |
|-------------|----------|-------|
| **WSL** | Windows users, OpenGL/GUI apps | [`docs/WSL.md`](docs/WSL.md) |
| **Dev container** | Linux/macOS, VS Code | [`docs/development/local-setup.md`](docs/development/local-setup.md#dev-container) |
| **Native Linux** | Linux desktop users | See below |

**Local Setup (Ubuntu/WSL):**

```bash
bash tools/dev/bootstrap.sh
```

This installs the pinned toolchain and system packages, syncs the Python
environment and installs the git hooks, then checks them with
`bash tools/dev/doctor.sh`.

### Build

The project builds with **Bazel** only ([`docs/BAZEL.md`](docs/BAZEL.md)), and
there is no Makefile. The checks beside the build -- linters, formatters, the
Python suites -- run their own tools; `.agents/project.toml`'s
`[commands.make]` table lists each one, and
`python3 -m tools.ci.targets run <name>` runs it as CI does.

```bash
# One-time: detect available features (Qt5, OpenGL, CUDA)
./tools/scripts/detect_bazel_features.sh

# Build and test
bazel build //libs/...
bazel test //libs/...

# Build and run line analyzer
bazel run //apps/line_analyzer:app_line_analyzer

# Advanced: sanitizer testing
bazel test --config=asan //libs/...  # Memory errors
bazel test --config=tsan //libs/...  # Data races

# Run benchmarks
bazel run //libs/lsd:bench_lsd     # LSD algorithm benchmarks
bazel run //libs/edge:bench_edge   # Edge detection benchmarks
bazel run -c opt //libs/lfd:bench_line_graph  # Line graph matching benchmarks
```

**Why Bazel?**

- Hermetic builds with reproducible results
- Automatic dependency management via Bazel Central Registry (no complex download scripts)
- Built-in caching for faster incremental builds
- Consistent behavior across different machines

## Applications

The project includes an interactive GUI application for line detection analysis:

**Line Analyzer** ([`apps/line_analyzer/`](apps/line_analyzer/README.md)):

- Qt-based interactive GUI for comprehensive line analysis
- A legacy application under GPL v3 terms (QCustomPlot), which stays beside the
  web version below
- Real-time parameter tuning and algorithm comparison
- Profile analysis and precision optimization
- Support for multiple detection algorithms (LSD variants, Phase Congruency, SUSAN, etc.)
- Edge detection visualization and gradient analysis

```bash
# Bazel (after running ./tools/scripts/detect_bazel_features.sh)
bazel run //apps/line_analyzer:app_line_analyzer
```

See the [apps documentation](apps/README.md) for details.

**Web Line Analyzer** ([`python/lsfm_analyzer/`](python/lsfm_analyzer/README.md)):

- Detect, tune, inspect and edit lines on a page in the browser, in a Jupyter
  widget or in an element of another page
- Line tools such as optimizing and joining, a 3D quality surface, line profiles
  and evaluation against ground truth
- Detector comparison, a search for a detector's best parameters against ground
  truth and the graph of connected lines
- Two pictures: their matched lines side by side and the 3D lines of the matches
- MIT licensed, in the wheel `lsfm-analyzer`
  ([install](python/lsfm_analyzer/README.md#install)), which starts with the
  command `lsfm-analyzer`

```bash
# From a checkout: starts the server and opens the page in the browser
bazel run --config=release //python/lsfm_analyzer:app
```

## Examples

The [`examples/`](examples/README.md) directory contains standalone programs demonstrating each library module:

| Category | Library | Key Demos |
|----------|---------|----------|
| [edge](examples/edge/README.md) | `libs/edge` | NMS variants, zero-crossing, edge linking, NFA validation |
| [geometry](examples/geometry/README.md) | `libs/geometry` | 2D/3D primitives, stereo vision, Plücker coordinates |
| [imgproc](examples/imgproc/README.md) | `libs/imgproc` | Gradient operators, FFT, steerable filters, pyramids |
| [lfd](examples/lfd/README.md) | `libs/lfd` | LBD descriptors, stereo/motion matching, video tracking |
| [lsd](examples/lsd/README.md) | `libs/lsd` | All LSD variants (EDLines, FGioi, Burns, EL, EP) |
| [thesis](examples/thesis/) | `libs/eval` | Publication-quality figure generation |

```bash
# Build and run an example
bazel run //examples/lsd:lsd
bazel run //examples/edge:edge_test -- /path/to/image.jpg
```

## Jupyter Tutorials

The [`examples/notebooks/`](examples/notebooks/) directory contains interactive Jupyter Notebooks — the **recommended starting point for Python developers** and for onboarding new team members. The tutorial series provides a structured learning path from CV basics to full evaluation pipelines.

| # | Notebook | Description |
|---|----------|-------------|
| 0 | [`intro_cv_primer`](examples/notebooks/intro_cv_primer.ipynb) | **Computer Vision Primer** — CV fundamentals with pure NumPy/Matplotlib (no library dependencies) |
| 1 | [`tutorial_1_fundamentals`](examples/notebooks/tutorial_1_fundamentals.ipynb) | **Library Fundamentals** — Gradients, geometry primitives, drawing, ValueManager |
| 2 | [`tutorial_2_pipelines`](examples/notebooks/tutorial_2_pipelines.ipynb) | **Edge & Line Detection Pipelines** — Full pipeline with all 9 LSD detectors |
| 3 | [`tutorial_3_evaluation`](examples/notebooks/tutorial_3_evaluation.ipynb) | **Performance Evaluation** — Benchmarking framework, result analysis and accuracy against ground truth |
| 4 | [`tutorial_4_algorithm`](examples/notebooks/tutorial_4_algorithm.ipynb) | **Algorithm Library** — Post-processing, accuracy evaluation, detector profiling, parameter optimization |
| 5 | [`tutorial_5_advanced_filters`](examples/notebooks/tutorial_5_advanced_filters.ipynb) | **Advanced Filters** — SUSAN and RCMG gradients, quadrature filters |
| 6 | [`tutorial_6_image_operators`](examples/notebooks/tutorial_6_image_operators.ipynb) | **Image Operators & Pipelines** — Blur, denoise, noise, geometric transforms, operator pipelines |
| 7 | [`tutorial_7_3d_geometry`](examples/notebooks/tutorial_7_3d_geometry.ipynb) | **3D Geometry & Camera Models** — 3D lines, planes, poses, camera hierarchy, projection |
| — | [`demo_pytorch_esd`](examples/notebooks/demo_pytorch_esd.ipynb) | **PyTorch Integration** — Object segmentation (SAM/YOLO) + ESD line extraction |
| — | [`intro_line_extraction_overview`](examples/notebooks/intro_line_extraction_overview.ipynb) | **API Reference** — Compact tour of all Python modules |
| — | [`demo_whats_new`](examples/notebooks/demo_whats_new.ipynb) | **What Is New** — Line graph matching, scores by shared length, the test of lines against chance and the color gradient |
| — | [`demo_web_line_analyzer`](examples/notebooks/demo_web_line_analyzer.ipynb) | **Web Line Analyzer** — Detect, tune and inspect lines in a notebook widget, with the result in Python, and its server and HTML element |
| — | [`demo_web_line_analyzer_parts`](examples/notebooks/demo_web_line_analyzer_parts.ipynb) | **Web Line Analyzer Parts** — A workflow of your own from single views of one session |
| — | [`demo_line_features`](examples/notebooks/demo_line_features.ipynb) | **Line Feature Demo** — LBD descriptor matching (float + OpenCV binary), runtime comparison, Rerun visualization |
| — | [`demo_rerun_lsd`](examples/notebooks/demo_rerun_lsd.ipynb) | **Rerun LSD Visualization** — Interactive line segment visualization with the inline Rerun viewer |
| — | [`demo_stereo_reconstruction`](examples/notebooks/demo_stereo_reconstruction.ipynb) | **Stereo Line Reconstruction** — Matching and triangulating line segments from a calibrated stereo pair, also in the web Line Analyzer's views |
| — | [`demo_3d_recon_synthetic`](examples/notebooks/demo_3d_recon_synthetic.ipynb) | **Synthetic 3D Line Reconstruction** — Stereo and multi-view reconstruction with known ground truth |

```bash
# Prerequisites: build the Python bindings and make them importable
python3 -m tools.ci.targets run bindings-env

# Open in VS Code (recommended) or start JupyterLab
source .venv/bin/activate && jupyter lab examples/notebooks/
```

See [`docs/JUPYTER.md`](docs/JUPYTER.md) for detailed setup and troubleshooting.

## Evaluation & Benchmarking

The [`evaluation/`](evaluation/README.md) directory contains performance benchmarks and precision evaluations:

- **[Performance Benchmarks](evaluation/performance/README.md)**: Computational efficiency of all core algorithms (gradient, NMS, LSD, GPU convolution/FFT). Uses a task registry with auto-discovery.
- **[GPU Results](https://github.com/waterben/LineExtraction/blob/cuda/evaluation/performance/README.md#measured-results)**: The GPU code and what was measured with it are on the [`cuda` branch](https://github.com/waterben/LineExtraction/tree/cuda), which is not merged yet. On a GTX 1060 and an RTX A3000, large convolutions, the FFT and, at 1080p and 4K, the line chain detector are faster than the CPU on all cores. A 3x3 convolution and the gradient often are not, once the image has to be copied.
- **[Thesis Evaluations](evaluation/thesis/)**: Precision and accuracy evaluations for gradient orientation, noise robustness, sub-pixel estimation, and color processing.
- **[Python Tools](evaluation/python/README.md)**: LBD descriptor benchmark & parameter sweep, line graph junction and matching benchmarks, 3D reconstruction benchmark, chart plotting, CSV tables, and LaTeX utilities.

```bash
# Run all performance benchmarks
bazel run //evaluation/performance:eval_performance

# Run specific precision evaluations
bazel run //evaluation/thesis:eval_gradient_orientation
bazel run //evaluation/thesis:eval_spe_precision
```

## Python Bindings

The core libraries have Python bindings via [pybind11](https://pybind11.readthedocs.io/),
providing access to all major algorithms from Python with NumPy integration:

| Module | Library | Documentation | Description |
|--------|---------|---------------|-------------|
| `le_imgproc` | `libs/imgproc` | [README](libs/imgproc/python/README.md) | Gradient filters, core types (Range, Value, FilterData) |
| `le_edge` | `libs/edge` | [README](libs/edge/python/README.md) | Edge detection, NMS, edge segment extraction |
| `le_geometry` | `libs/geometry` | [README](libs/geometry/python/README.md) | Line, LineSegment, Polygon, drawing, LineOptimizer |
| `le_eval` | `libs/eval` | [README](libs/eval/python/README.md) | Performance benchmarking framework |
| `le_lsd` | `libs/lsd` | [README](libs/lsd/python/README.md) | Line segment detection algorithms |
| `le_lfd` | `libs/lfd` | [README](libs/lfd/python/README.md) | LBD/LR descriptors, matchers, filters |
| `le_algorithm` | `libs/algorithm` | [README](libs/algorithm/python/README.md) | Post-processing, accuracy, parameter optimization |
| `le_gpu` | `libs/gpu` | [README](libs/gpu/python/README.md) | Gradient, edge sources, filters, line descriptors, line filters, line matchers, matcher and line detector that switch between CPU and GPU, and line detection of a video in the background |

The Python package [`lsfm`](python/lsfm/README.md) in `python/lsfm/` re-exports
these modules and adds stereo line reconstruction, synthetic scenes with ground
truth, test image paths and notebook helpers.

```python
import numpy as np
import le_lsd
import le_geometry as geo

# Detect line segments
img = np.zeros((200, 200), dtype=np.uint8)
img[40:160, 40:160] = 255

det = le_lsd.LsdCC()
det.detect(img)
segments = det.line_segments()

# Visualize
vis = np.stack([img, img, img], axis=-1)
result = geo.draw_lines_random(vis, segments)
```

```bash
# Build all Python bindings
bazel build //libs/imgproc/python:le_imgproc //libs/edge/python:le_edge \
            //libs/geometry/python:le_geometry //libs/eval/python:le_eval \
            //libs/lsd/python:le_lsd //libs/lfd/python:le_lfd \
            //libs/gpu/python:le_gpu //libs/algorithm/python:le_algorithm

# Run all Python tests
bazel test //libs/imgproc/python:test_le_imgproc \
           //libs/edge/python:test_le_edge \
           //libs/geometry/python:test_le_geometry \
           //libs/eval/python:test_le_eval \
           //libs/lsd/python:test_le_lsd \
           //libs/lfd/python:test_le_lfd \
           //libs/gpu/python:test_le_gpu \
           //libs/algorithm/python:test_le_algorithm

# Run Python example scripts
bazel run //examples/lsd/python:lsd_demo
bazel run //examples/edge/python:edge_demo
bazel run //examples/imgproc/python:filter_demo
```

### Module Dependency Graph

```
le_imgproc       le_geometry       le_eval
(filters)        (primitives)      (benchmarks)
    │                 │                 │
    ▼                 │                 │
 le_edge              │                 │
(NMS, ESD)            │                 │
    │                 │                 │
    ▼                 ▼                 │
         le_lsd                         │
    (LSD detectors)                     │
              │                         │
              ▼                         │
          le_lfd                        │
  (descriptors, matchers, filters)      │
              │                         │
              ▼                         ▼
                  le_algorithm
         (post-processing, optimization,
          accuracy, presets)
```

`le_gpu` stands beside this graph: it needs `le_geometry`, for the lines its line
descriptors, filters and matchers take, `le_edge`, whose edge source interface its edge
sources have, and `le_lsd`, whose detector interface its line detector has.

### Pip Package (Wheel)

Each [release](https://github.com/waterben/LineExtraction/releases) has the
wheels attached. Download the ones you need and install them into a Python 3.12
virtualenv on Linux x86_64:

```bash
pip install lsfm-*.whl                      # the library, MIT
pip install lsfm_analyzer-*.whl             # optional: the web Line Analyzer, MIT
pip install lsfm_contrib-*.whl              # optional: third-party algorithms, their own licenses
```

`lsfm-analyzer` and `lsfm-contrib` need the `lsfm` wheel of the same release,
so install them in the same command or after it. The checksums are in the
release's `SHA256SUMS`.

The Python bindings can be packaged as a pip-installable wheel — a single `.whl` file
containing all 8 native modules:

```bash
# Build the wheel, optimized
bazel build --config=release //python:lsfm_wheel

# Install (into any virtualenv)
pip install bazel-bin/python/lsfm-*.whl
```

After installation, all modules are available system-wide:

```python
import le_lsd
from lsfm import le_edge, le_geometry
from lsfm.data import TestImages
```

OpenCV, Eigen etc. are statically linked, so the wheel runs without a compiler on any
Linux x86_64 machine with Python 3.12 and glibc 2.38 or newer (Ubuntu 24.04).
A build with CUDA gives [a wheel of its own](docs/BAZEL.md#the-cuda-wheel), which takes
NVIDIA's libraries from PyPI.
A second wheel, `lsfm-contrib`, holds the third-party algorithms LSD, EDLines and SUSAN,
each under its own license
([The Contrib Wheel](docs/BAZEL.md#the-contrib-wheel)).
A third, `lsfm-analyzer`, is the web Line Analyzer on top of `lsfm`
([The Line Analyzer Wheel](docs/BAZEL.md#the-line-analyzer-wheel)).
See [`docs/BAZEL.md`](docs/BAZEL.md#python-wheel-package) for details.

## Dependencies

Bazel manages the dependencies; Qt5 comes from the system installation:

| Dependency | Version | Purpose |
|------------|---------|---------|
| OpenCV | 4.12+ | Image processing, computer vision |
| opencv_contrib | 4.12+ | Extended modules (line_descriptor, ximgproc) |
| Eigen3 | 3.4+ | Linear algebra |
| LBFGS++ | 0.4.0 | Box-constrained line optimization (L-BFGS-B) |
| cppoptlib | 2.0.0 | Optional line optimizer with BFGS and CG |
| Google Test | 1.15+ | Unit testing |
| Google Benchmark | 1.9+ | Performance benchmarking |
| Qt5 | 5.15+ | GUI applications (optional) |

## Documentation

| Document | Description |
|----------|-------------|
| [`docs/README.md`](docs/README.md) | **Start here:** where to find what, and how to add to it |
| [`docs/concepts/`](docs/concepts/README.md) | How the algorithms work, one page per idea |
| [`docs/results/`](docs/results/README.md) | What was measured, one report per question |
| [`docs/since-the-thesis.md`](docs/since-the-thesis.md) | What is new or different since the thesis this library comes from |
| [`docs/BAZEL.md`](docs/BAZEL.md) | Bazel build system, feature flags, targets |
| [`docs/development/local-setup.md`](docs/development/local-setup.md) | Toolchain, dev container and native setup |
| [`docs/WSL.md`](docs/WSL.md) | Windows Subsystem for Linux setup |
| [`docs/JUPYTER.md`](docs/JUPYTER.md) | Jupyter Notebook tutorials and Python onboarding |
| [`docs/RERUN.md`](docs/RERUN.md) | Rerun visualization — viewer setup, C++ SDK, Python SDK, Jupyter |
| [`resources/README.md`](resources/README.md) | Datasets, ground truth, presets, data sources |

### API Documentation

Generate API documentation with Doxygen:

```bash
python3 -m tools.ci.targets run docs-cpp   # uv run python -m tools.cpp.api_docs
```

Output: `build/doxygen/html/index.html`

## License

[![License](http://img.shields.io/:license-mit-blue.svg?style=flat-square)](http://badges.mit-license.org)

**[MIT license](http://opensource.org/licenses/mit-license.php)** - Main codebase

⚠️ **Important License Notice:**

The core LineExtraction library and tools are licensed under MIT. However, the project includes third-party code and GUI components under **different licenses**:

### Library Dependencies

- **OpenCV** ([Apache License 2.0](https://opencv.org/license/), since OpenCV 4.5.0; this project uses 4.12.0) - Image processing library
  - Used throughout libs/ for image operations
  - License terms acknowledged in project dependencies

### Third-Party Algorithm Implementations

- **`third-party/contrib/matlab_coder/`** - MATLAB Coder generated code ([Academic License](third-party/contrib/matlab_coder/README.md))
  - Auto-generated from MATLAB implementations
  - Subject to MATLAB Coder license restrictions
  - Academic use only

- **`third-party/contrib/lsd_external/`** - External LSD implementations ([Mixed Licenses](third-party/contrib/lsd_external/README.md))
  - LSD by Grompone von Gioi: **AGPL v3.0** (strong copyleft, requires source disclosure)
  - EDLines Zero: BSD-style with citation requirement

- **`third-party/contrib/imgproc_external/`** - External image processing implementations ([Various Licenses](third-party/contrib/imgproc_external/README.md))
  - SUSAN: Crown Copyright (research only, must not be sold)

### GUI Components (Qt-based)

- **`third-party/qplot/`** - QCustomPlot plotting library ([GPL v3](third-party/qplot/README.md))
  - Interactive plotting widget
  - **GPL v3** requires derivative works to be GPL-licensed
  - Commercial licensing available from QCustomPlot author

- **`third-party/qplot3d/`** - QwtPlot3D adapted to Qt5 ([zlib, bundled GL2PS under LGPL v2+ or the GL2PS License](third-party/qplot3d/README.md))
  - 3D surface plots in the Line Analyzer
  - Not a QCustomPlot extension

- **`apps/line_analyzer/`** - Line Analyzer GUI application
  - Uses **Qt5** framework (LGPL v3 / GPL v2/v3 / Commercial)
  - Uses QCustomPlot (GPL v3) → **entire app is GPL v3**
  - See [Line Analyzer README](apps/line_analyzer/README.md) for details

### Qt5 Framework Licensing

The Line Analyzer application uses Qt5, which offers multiple licensing options:

- **LGPL v3**: Allows dynamic linking in proprietary apps (most common for open-source)
- **GPL v2/v3**: For applications distributed under GPL
- **Commercial Qt License**: For proprietary closed-source applications

**Note:** Since Line Analyzer uses QCustomPlot (GPL v3), the entire application is effectively **GPL v3**, regardless of Qt licensing choice.

### Summary Table

| Component | License | Commercial Use | Source Disclosure | Notes |
|-----------|---------|----------------|-------------------|-------|
| Core Libraries (`libs/`) | **MIT** | ✅ Yes | ❌ No | The LBD descriptor and the binomial NFA are adapted from BSD-3-Clause and MIT code, see [LICENSES](docs/LICENSES.md) |
| `contrib/matlab_coder` | Academic | ❌ No | - | MATLAB restrictions |
| `contrib/lsd_external/lsd_fgioi` | **AGPL v3** | ⚠️ Complex | ✅ Yes | Strong copyleft |
| `contrib/lsd_external/edlines` | BSD-style | ✅ Yes | ❌ No | Citation required |
| `contrib/imgproc_external/susan` | Crown Copyright | ❌ No | ❌ No | Research only |
| `qplot` | **GPL v3** | ⚠️ No* | ✅ Yes | *Unless commercial license |
| `qplot3d` | zlib (QwtPlot3D), LGPL v2+ or GL2PS License (GL2PS) | ✅ Yes | ⚠️ LGPL parts only | QwtPlot3D, not QCustomPlot |
| `apps/line_analyzer` | **GPL v3** | ⚠️ No* | ✅ Yes | Due to QCustomPlot |
| Qt5 Framework | LGPL v3 / GPL / Commercial | ✅ Yes* | ⚠️ LGPL: Dynamic only | *Depends on license chosen |

### For Commercial Use

If you need to use this project in proprietary/commercial software:

1. **Option 1: Use MIT components only**
   - Use core libraries (`libs/edge`, `libs/geometry`, `libs/imgproc`, etc.)
   - The core targets (`lib_lsd`, `lib_imgproc`, ...) and the Python modules
     `le_lsd`, `le_imgproc`, ... do not link `third-party/contrib/`. The
     wrappers around contrib code are separate targets that only comparison
     tools, evaluation and tests use: `//libs/lsd:lib_lsd_contrib`
     (`LsdFGioi`, `LsdEDLZ`), `//libs/imgproc:lib_imgproc_contrib`
     (`SusanGradient`, `PCMatlab`), `//libs/lsd:lib_lsd_susan` (the SUSAN
     variant of `LsdEL`) and the Python modules `le_lsd_contrib`,
     `le_imgproc_contrib` and `le_lsd_susan`. They carry the Bazel tag
     `contrib`, so `bazel build //... --build_tag_filters=-contrib` skips them
   - Build custom visualization (avoid QCustomPlot/Line Analyzer)

2. **Option 2: Obtain commercial licenses**
   - Purchase QCustomPlot commercial license
   - Purchase Qt commercial license
   - Contact MATLAB Coder authors for commercial terms
   - Contact LSD AGPL authors for alternative licensing

3. **Option 3: Comply with GPL**
   - Release your application under GPL v3
   - Provide source code to users
   - Accept GPL restrictions

**See individual README files in [`third-party/`](third-party/) for detailed licensing information and usage restrictions.**

**[docs/LICENSES.md](docs/LICENSES.md) is the full ledger** of vendored code, dependencies and datasets, and `python3 tools/license_check.py` checks that no core target depends on non-permissive code.
