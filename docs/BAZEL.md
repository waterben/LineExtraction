# Bazel Build System for LineExtraction

Bazel is LineExtraction's only build system. It provides hermetic builds,
automatic dependency management via the Bazel Central Registry (BCR), and reproducible
builds across different machines.

## Quick Start

```bash
# Detect and configure available features (Qt5, OpenGL, CUDA)
./tools/scripts/detect_bazel_features.sh

# Build all libraries
bazel build //libs/...

# Run all tests
bazel test //libs/...

# Build and run the line analyzer (requires Qt5)
bazel run //apps/line_analyzer:app_line_analyzer

# Build and run the web Line Analyzer, which opens in the browser (no Qt5)
bazel run --config=release //python/lsfm_analyzer:app
```

## Prerequisites

- **Bazel 9.3.0** (pinned in `.bazelversion`; Bazelisk picks it up)
- **GCC or Clang** compiler
- **System libraries** (optional, for GUI features):
  - Qt5 (`libqt5-dev`)
  - OpenGL/GLU (`libgl1-mesa-dev libglu1-mesa-dev`)

## Feature Detection

The project includes automatic feature detection. Run once after setup:

```bash
./tools/scripts/detect_bazel_features.sh
```

This creates `.bazelrc.user` with detected features (Qt5, OpenGL, CUDA).
The setup (`python3 -m tools.ci.targets run setup`, which
`tools/dev/bootstrap.sh` and the dev container call) runs it once, when there
is no `.bazelrc.user` yet, and CI's
setup action runs it on every job, so the Qt app and the OpenGL paths are
built and tested there too.
After running, you can build without explicit flags:

```bash
# Before: bazel build --//tools/bazel/features:qt5=true //apps/line_analyzer:app_line_analyzer
# After:  bazel build //apps/line_analyzer:app_line_analyzer
```

## Feature Flags

Features can be enabled/disabled via command-line flags or `.bazelrc.user`:

| Feature | Flag | Default | Description |
|---------|------|---------|-------------|
| Qt5 | `--//tools/bazel/features:qt5` | `false` | GUI applications (line_analyzer, qplot) |
| OpenGL | `--//tools/bazel/features:opengl` | `false` | 3D visualization (qplot3d, geometry_gl) |
| CUDA | `--//tools/bazel/features:cuda` | `false` | OpenCV's CUDA modules and the GPU benchmarks ([CUDA](#cuda)) |
| cppoptlib | `--//tools/bazel/features:cppoptlib` | `false` | The line optimizer's solver: cppoptlib (BFGS, L-BFGS-B, CG) instead of LBFGS++ (L-BFGS-B) |

**Note:** OpenCV photo module is always available (requires opencv >= 4.12.0.bcr.1 in [MODULE.bazel](../MODULE.bazel)).

### CUDA

The flag builds OpenCV with CUDA, adds the modules `cudev`, `cudaarithm`,
`cudafilters`, `cudawarping` and `cudafeatures2d` of opencv_contrib, and
compiles the CUDA paths of `//libs/gpu` and the CUDA tasks of
`//evaluation/performance:eval_performance`:

```bash
bazel test --//tools/bazel/features:cuda=true //evaluation/performance:test_cuda
bazel run -c opt --//tools/bazel/features:cuda=true //evaluation/performance:eval_performance -- -lp -co -f GPU
```

It needs a CUDA toolkit on the machine, which
[rules_cuda](https://github.com/bazel-contrib/rules_cuda) finds through
`CUDA_PATH`, the `PATH` or `/usr/local/cuda`, and an NVIDIA driver to run. CUDA 12.6
is what it was tested with, on Linux and, with MSVC, on Windows; CUDA 13 no
longer supports Pascal GPUs.
The CI and GPU-runner behavior is specified in
[the tooling-cuda-build-ci spec](../openspec/specs/tooling-cuda-build-ci/spec.md).

CUDA 13 cannot compile for a compute capability below 7.5, so a CUDA 13 build
names the architecture of its device twice: `--@opencv//:cuda_arch=86` sets what
OpenCV is built for and reports (`52`, nvcc's default for CUDA 12, without it),
and `--@@rules_cuda+//cuda:archs=sm_86` sets what the CUDA sources compile for.
`--repo_env=CUDA_PATH=/usr/local/cuda-13.0` picks the toolkit where several are
installed. OpenCV's `cuda_info.cpp` reads `cudaDeviceProp` members CUDA 13
removed, so the registry's OpenCV carries a patch that reads them through
`cudaDeviceGetAttribute`. After editing a file of the local registry, run
`bazel shutdown`: the running server keeps the old entry.
The flag is an alias of `@opencv//:with_cuda`, so OpenCV and the code calling it
always agree. Everything that links OpenCV then also links the CUDA runtime
libraries, the Python wheel included ([the CUDA wheel](#the-cuda-wheel)).

The flag builds the code; whether it runs on the GPU is decided at run time by
[`libs/gpu`](../libs/gpu/README.md). A CUDA build runs on a machine without a
GPU and then uses the CPU. `LSFM_BACKEND` (`auto`, `cpu` or `cuda`),
`LSFM_MIN_PIXELS` and `LSFM_CUDA_DEVICE` set the policy of a program that reads
them with `BackendPolicy::from_environment()` (`le_gpu.BackendPolicy.from_environment()`
in Python), and `LSFM_CALIBRATION` names the file of measured crossovers
(by default `lsfm/calibration.json` under `XDG_CONFIG_HOME`, `~/.config` or
`APPDATA`), which applies only on the device it was measured on. The rules are
in [the backend policy spec](../openspec/specs/gpu-backend-policy/spec.md).
`bazel run -c opt --//tools/bazel/features:cuda=true //libs/gpu:lsfm_gpu_calibrate` times the gradients,
the edge sources, the frequency-domain operators, the line descriptors, the line filters, the line matchers, the descriptor matcher and the line chain detector on the machine's CPU and GPU and writes that file; its
`--sizes` and `--counts` options limit the sweep ([the command](../libs/gpu/README.md#measuring-the-crossover)).

On Windows the CUDA build needs two settings, both in `.bazelrc`:
`--features=-external_include_paths`, because rules_cuda's MSVC toolchain does
not implement that feature and `nvcc` would otherwise never see the
dependencies' include paths, and `--test_env=PATH`, so a test finds the CUDA
toolkit's DLLs, which Bazel's fixed test `PATH` leaves out. Neither is limited
to CUDA builds: every Windows build searches external headers as ordinary
includes (the warnings of external sources stay silenced by `--per_file_copt`),
and every Windows test receives the caller's whole `PATH`. A `--config` that
holds both for CUDA builds alone could scope them, but it would change how a
CUDA build on Windows is started and has not been tried. They were checked on
oxygen's GTX 1060 with CUDA 12.6 and MSVC, where `test_cuda` passes.

CI keeps the CUDA build compiling: `.github/workflows/cuda.yml` installs the
CUDA release `CUDA_VERSION` in `containers/packages/toolchain.env` names, the
release oxygen's GTX 1060 runs, from NVIDIA's apt
repository on a hosted Linux runner and builds `//libs/...` and
`//evaluation/performance/...` with the flag on, on every pull request
(whatever its base branch) and every push to `main` or `cuda` that changes
`libs/`, `evaluation/performance/`, `tools/bazel/`, `tools/release/`,
`tools/dev/install-cuda.sh`, `containers/packages/toolchain.env`,
`python/BUILD.bazel`, `MODULE.bazel`, its lock, `.bazelrc` or `.bazelversion`,
and by hand. It also builds the CUDA wheel and runs it on the CPU. The hosted
runner has no GPU, so that job tests nothing on one; a second workflow runs `test_cuda` and the
`//libs/gpu` tests by hand, or for a
pull request from this repository labeled `ci:gpu`, on the project's own GPU
runners
([GPU runners](development/ci.md#gpu-runners)).

The tests that need a CUDA device skip on a machine without one. Pass
`--test_env=LSFM_REQUIRE_CUDA_DEVICE=1`, as the GPU runners do, to make a
missing device a failure instead.

A library that gets a GPU path compiles its own `.cu` files with
`project_cuda_library` from `tools/bazel/cuda.bzl`, which globs `src/**/*.cu`,
compiles them as C++20 with the warnings nvcc's host code passes, and leaves the
target incompatible without the flag, so `//...` skips it. The library takes
that target, and the OpenCV modules, through `if_cuda_enabled` from
`tools/bazel/features/features.bzl`; only `.cu` files and the `.cuh` headers they
share include CUDA headers
([`libs/gpu`](../libs/gpu/README.md#kernels) is the example).

On Windows the CUDA build needs two settings, both in `.bazelrc`:
`--features=-external_include_paths`, because rules_cuda's MSVC toolchain does
not implement that feature and `nvcc` would otherwise never see the
dependencies' include paths, and `--test_env=PATH`, so a test finds the CUDA
toolkit's DLLs, which Bazel's fixed test `PATH` leaves out. Neither is limited
to CUDA builds: every Windows build searches external headers as ordinary
includes (the warnings of external sources stay silenced by `--per_file_copt`),
and every Windows test receives the caller's whole `PATH`.

### Manual Configuration

Create or edit `.bazelrc.user` (git-ignored):

```bash
# Enable Qt5 and OpenGL on this machine
build --//tools/bazel/features:qt5=true
build --//tools/bazel/features:opengl=true

# Or exclude Qt5 targets entirely
build --build_tag_filters=-qt5
test --test_tag_filters=-qt5
```

## Build Commands

### Basic Usage

```bash
# Build everything
bazel build //...

# Build specific targets
bazel build //libs/lsd:lib_lsd
bazel build //apps/line_analyzer:app_line_analyzer
bazel build //examples/edge:edge_test

# Run tests
bazel test //...
bazel test //libs/geometry:test_camera
bazel test --test_output=all //libs/...  # Verbose output

# Run binaries
bazel run //examples/lsd:lsd
bazel run //apps/line_analyzer:app_line_analyzer -- --help
```

### Compiler Selection

```bash
# GCC (default)
bazel build --config=gcc //...

# Clang
bazel build --config=clang //...
```

### Build Modes

```bash
# Default: no optimization, quick to compile
bazel build //...

# Release, the fastest: -O3 with fast-math, as the wheels ship it
bazel build --config=release //...

# Safe: -O2 with strict floating point
bazel build --config=safe //...

# Debug: -g, -O0, no optimization
bazel build --config=debug //...

# Extended debug features (gdb-friendly)
bazel build --config=debugging_feature //...
```

**Measure run times only with `--config=release`.** The default build is several
times slower, and the thesis' tables were measured with `-O3 -ffast-math` too.

`--config=release` lets the compiler reorder sums in this repository's own code
(`-ffast-math`), so a result can differ from a safe build's in its last digits, and a
value that lies on a threshold can fall on the other side. NaN and infinity keep
working (`-fno-finite-math-only`), since the library marks missing values with them.
With them, GCC does not vectorize some loops that take the largest or smallest of many
floating-point values ([measured](results/finite-math.md)). Where such a loop matters,
check blocks of values against a limit instead, as the least-squares splits do. It also
keeps calls such as `atan2` or `cos` scalar, unless a loop uses
`lsfm::vmath` (`utility/vector_math.hpp`), which the release build vectorizes with GCC on
x86-64 and glibc 2.35 or newer.
Dependencies such as OpenCV are compiled without fast-math. Use `--config=safe` where a
result must not depend on the compiler's order of a sum, such as when two builds are
compared bit by bit. `eval_performance` says at its start which build it is.

### Sanitizers

Use sanitizers to detect memory errors and data races:

```bash
# Address Sanitizer (memory errors, buffer overflows, use-after-free)
bazel test --config=asan //libs/...
bazel run --config=asan //libs/utility:test_value

# Thread Sanitizer (data races, deadlocks)
bazel test --config=tsan //libs/...
```

**Note:** Sanitizer builds are slower and use more memory. Don't combine multiple sanitizers.
With `--//tools/bazel/features:cuda=true` the configurations also instrument the host code
of the `.cu` files, through rules_cuda's `host_copts`. Kernels on the GPU are not covered;
NVIDIA's `compute-sanitizer` checks those.

### Package Macros and Warnings

Every package under `libs/` builds through the `project_cc_*` macros in
`tools/bazel/cc.bzl`, never `cc_library` and its siblings directly:

```python
load("//tools/bazel:cc.bzl", "project_cc_benchmarks", "project_cc_library", "project_cc_tests")

project_cc_library(
    name = "lib_my",           # srcs from src/, headers from include/
    deps = ["//libs/utility:lib_utility"],
)

project_cc_tests(deps = [":lib_my"])        # one cc_test per tests/test_*.cpp
project_cc_benchmarks(deps = [":lib_my"])   # one binary per benchmarks/bench_*.cpp
```

The macros add the strict warning set (`WARNINGS` in `cc.bzl`: `-Wall -Wextra
-Wpedantic -Wconversion -Wsign-conversion -Weffc++ -Wold-style-cast` and more)
and `-Werror`, which `.bazelrc` turns on for every build through
`--config=werror`; `--//tools/bazel:werror=false` lifts it for one command.
A test or benchmark that links non-MIT code is listed in the macro's
`contrib` argument and gets the `contrib` tag.

Code outside `libs/` -- examples, the app, evaluation and `third-party/` --
uses the sets in `tools/bazel/copts.bzl` (`LE_COPTS`, `LE_COPTS_COMPAT`,
`LE_THIRD_PARTY_COPTS`, `LE_THIRD_PARTY_C_COPTS`), derived from the same lists.

### External Header Warnings

External headers (OpenCV, Eigen) are treated as system includes via the patched
OpenCV module in the local registry (`opencv 4.12.0.bcr.1-LE`). This uses
`-isystem`, so strict warnings only apply to project code.

See `tools/bazel/features/README.md` for details on compiler options.

## Project Structure

```
LineExtraction/
├── MODULE.bazel              # Bzlmod dependencies (BCR)
├── .bazelrc                  # Global Bazel configuration
├── .bazelrc.user             # Local settings (git-ignored, auto-generated)
├── .bazelversion             # Bazel version (9.3.0)
├── BUILD.bazel               # Root BUILD file
├── bazel/
│   ├── BUILD.bazel           # Feature flags (bool_flag, config_setting)
│   ├── features.bzl          # Helper functions (if_qt5_enabled, etc.)
│   └── README.md             # Feature flag documentation
├── libs/*/BUILD.bazel        # Library targets
├── apps/*/BUILD.bazel        # Application targets
├── examples/*/BUILD.bazel    # Example targets
├── third-party/
│   ├── qplot/BUILD.bazel     # Qt plotting library
│   ├── qplot3d/BUILD.bazel   # Qt 3D plotting library
│   └── opencv_wrapper/       # OpenCV utilities
└── tools/
    ├── bazel/
    │   ├── qt5.bzl           # Qt5 MOC/UIC build rules
    │   ├── copts.bzl         # Shared compiler flags
    │   ├── pybind.bzl        # pybind11 build rules
    │   ├── cuda.bzl          # CUDA kernel build rules
    │   ├── requirements.in   # Direct pip deps (input)
    │   ├── requirements_lock.txt  # Generated lockfile (pip.parse)
    │   └── registry/         # Local Bazel registry (patched or missing modules)
    └── scripts/
        └── detect_bazel_features.sh  # Feature detection
```

## Dependencies (February 2026)

Managed via Bzlmod (`MODULE.bazel`):

| Dependency | Version | Source |
|------------|---------|--------|
| OpenCV | 4.12.0.bcr.1 | BCR |
| opencv_contrib | 4.12.0.bcr.1 | Local Registry |
| libjpeg_turbo | 3.1.3.bcr.2 | BCR |
| GoogleTest | 1.15.2 | BCR |
| Google Benchmark | 1.9.1 | BCR |
| Eigen | 3.4.0 | http_archive |
| LBFGS++ | 0.4.0 | new_git_repository |
| cppoptlib | 2.0.0 | http_archive |
| bazel_skylib | 1.9.0 | BCR |
| rules_cc | 0.2.15 | BCR |
| rules_python | 1.1.0 | BCR |

### Python Dependencies (pip)

Python packages used by Bazel `py_test` and `py_binary` targets are managed via
a **requirements lockfile** (`tools/bazel/python/requirements_lock.txt`).  The lockfile
is auto-generated from `tools/bazel/python/requirements.in` — **never edit it by hand**.

#### Files

| File | Role |
|------|------|
| `pyproject.toml` | All project Python deps — used by the local `.venv/` (via `uv`) |
| `tools/bazel/python/requirements.in` | Direct deps for Bazel targets (subset of `pyproject.toml`) |
| `tools/bazel/python/requirements_lock.txt` | Auto-generated lockfile consumed by `pip.parse` in `MODULE.bazel` |

#### Adding a new pip dependency

1. Add the package to **both** `pyproject.toml` and `tools/bazel/python/requirements.in`:

   ```bash
   # pyproject.toml  →  project.dependencies
   # tools/bazel/python/requirements.in  →  new line
   ```

2. Regenerate the Bazel lockfile:

   ```bash
   uv pip compile tools/bazel/python/requirements.in \
       -o tools/bazel/python/requirements_lock.txt \
       --python-version 3.12
   ```

3. Install into the local venv:

   ```bash
   uv pip install <package>
   ```

4. Reference the package in your `BUILD.bazel`:

   ```python
   py_binary(
       name = "my_script",
       srcs = ["my_script.py"],
       deps = [
           "@pip//matplotlib",
           "@pip//numpy",
       ],
   )
   ```

   **Note:** Bazel pip package names are **lowercased** and use **underscores**
   (e.g. `@pip//pillow`, not `@pip//Pillow`).

#### Currently available packages

| Package | Bazel target | Used by |
|---------|-------------|---------|
| numpy | `@pip//numpy` | Tests, examples |
| pytest | `@pip//pytest` | All `py_test` targets |
| matplotlib | `@pip//matplotlib` | Filter demo example |
| Pillow | `@pip//pillow` | Filter demo example |

### opencv_contrib Modules

The following opencv_contrib modules are available for use:

| Module | Bazel Target | Description |
|--------|--------------|-------------|
| xfeatures2d | `@opencv_contrib//:xfeatures2d` | Extra 2D features (SIFT, SURF, DAISY) |
| line_descriptor | `@opencv_contrib//:line_descriptor` | Line segment detection and description |
| ximgproc | `@opencv_contrib//:ximgproc` | Extended image processing |
| cudaarithm | `@opencv_contrib//:cudaarithm` | Matrix arithmetic and FFT on the GPU, without `gemm`, which needs cuBLAS (CUDA builds only) |
| cudafilters | `@opencv_contrib//:cudafilters` | Image filters on the GPU (CUDA builds only) |
| cudawarping | `@opencv_contrib//:cudawarping` | Resize, remap, warp and pyramids on the GPU (CUDA builds only) |
| cudafeatures2d | `@opencv_contrib//:cudafeatures2d` | Descriptor matchers, FAST and ORB on the GPU (CUDA builds only) |
| xphoto | `@opencv_contrib//:xphoto` | Extra photo processing |
| features2d | `@opencv_contrib//:features2d` | Feature detection/description |
| tracking | `@opencv_contrib//:tracking` | Visual object tracking |

**Note:** opencv_contrib modules require linking against both OpenCV core and the specific module.

## Component Status

### Core Libraries (✅ All working)

| Target | Status | Notes |
|--------|--------|-------|
| `//libs/utility` | ✅ | Core utilities |
| `//libs/geometry:lib_geometry_core` | ✅ | Geometry primitives |
| `//libs/imgproc` | ✅ | Image processing |
| `//libs/edge` | ✅ | Edge detection |
| `//libs/lsd` | ✅ | Line Segment Detector |
| `//libs/lfd` | ✅ | Line Feature Detector |
| `//libs/eval` | ✅ | Evaluation framework |
| `//libs/algorithm` | ✅ | Post-processing, accuracy evaluation, parameter optimization, presets |

### Third-Party Libraries

| Target | Status | Notes |
|--------|--------|-------|
| `//third-party/qplot` | ✅ | Requires `--//tools/bazel/features:qt5=true` |
| `//third-party/qplot3d` | ✅ | Requires Qt5 + OpenGL |

### Applications

| Target | Status | Notes |
|--------|--------|-------|
| `//apps/line_analyzer:app_line_analyzer` | ✅ | Requires Qt5, OpenGL |
| `//python/lsfm_analyzer:app` | ✅ | The web Line Analyzer; run with `--config=release` |

### Tests

**77/77 tests passing** ✅

```bash
bazel test //libs/...
```

### Benchmarks

Performance benchmarks using Google Benchmark:

| Target | Algorithms | Description |
|--------|------------|-------------|
| `//libs/lsd:bench_lsd` | LsdCC, LsdCP, LsdEL, LsdEP, LsdBurns, LsdFBW, LsdFGioi, LsdEDLZ | All 8 LSD variants |
| `//libs/edge:bench_edge` | Sobel, Scharr, NMS, EsdSimple, EsdDrawing, EsdLinking, EsdPattern | Gradient, NMS and ESD benchmarks |
| `//libs/gpu:bench_matcher` | SwitchedMatcher in mode cpu, cuda and auto | Descriptor matching ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/gpu:bench_lbd` | SwitchedLbd in mode cpu, cuda and auto | LBD descriptors of line segments ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/gpu:bench_lr_descriptor` | SwitchedLrDescriptor in mode cpu, cuda and auto | Left-right descriptors of line segments ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/gpu:bench_line_filter` | SwitchedStereoLineFilter and SwitchedMotionLineFilter in mode cpu, cuda and auto | Candidate pairs of lines ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/gpu:bench_line_matcher` | SwitchedStereoLineMatcher and SwitchedMotionLineMatcher in mode cpu, cuda and auto, StereoLineMatcher and MotionLineMatcher | Matches of the lines of two images ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/gpu:bench_line_stream` | LineStream and LsdChains in mode cpu and cuda | Line segment detection of moving frames, one by one and with a second frame always waiting ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/gpu:bench_lsd_chains` | LsdChains in mode cpu, cuda and auto, and LsdCC | Line segment detection from the image to the segments ([benchmark](../libs/gpu/README.md#benchmark)) |
| `//libs/lfd:bench_line_graph` | LineGraphMatcher | Matching of two line graphs, with and without prepared views |

```bash
# Run all LSD benchmarks
bazel run //libs/lsd:bench_lsd

# Run all edge benchmarks
bazel run //libs/edge:bench_edge

# Filter specific algorithm
bazel run //libs/lsd:bench_lsd -- --benchmark_filter="BM_LsdCC"

# Export to JSON
bazel run //libs/lsd:bench_lsd -- --benchmark_format=json > lsd_bench.json
```

## Data Dependencies (Datasets)

The project supports external image datasets for evaluation and testing.

### BSDS500 (Auto-Download)

The Berkeley Segmentation Dataset is automatically downloaded when needed:

```starlark
# In BUILD.bazel
cc_test(
    name = "my_eval_test",
    data = ["@bsds500//:all"],
    deps = ["//libs/eval:lib_eval"],
)
```

**Bazel Targets:**

- `@bsds500//:all` - All images (~500 images, ~50MB)
- `@bsds500//:train` - Training set
- `@bsds500//:test` - Test set
- `@bsds500//:val` - Validation set

### MDB (Manual Setup)

The Middlebury Stereo Dataset is downloaded by a script (~500 MB for all resolutions):

```bash
# Download and setup MDB dataset
./tools/scripts/setup_mdb_dataset.sh --resolution all

# Or only quarter resolution (~30 MB)
./tools/scripts/setup_mdb_dataset.sh --resolution Q
```

**Bazel Targets:**

- `//resources/datasets:mdb_q` - Quarter resolution
- `//resources/datasets:mdb_h` - Half resolution
- `//resources/datasets:mdb_f` - Full resolution

### Using Datasets in C++ Code

```cpp
#include <eval/runfiles.hpp>

int main(int argc, char** argv) {
    auto runfiles = lsfm::Runfiles::Create(argv[0]);

    // Automatic path resolution (Bazel runfiles or a standalone run)
    std::string bsds_path = runfiles->Rlocation("bsds500/BSDS500/data/images/train");
    std::string mdb_path = runfiles->Rlocation("line_extraction/resources/datasets/MDB/MiddEval3-Q");
}
```

## Adding New Features

To add a new feature flag:

1. Add `bool_flag` and `config_setting` in `tools/bazel/features/BUILD.bazel`:

```python
bool_flag(
    name = "my_feature",
    build_setting_default = False,
)

config_setting(
    name = "my_feature_enabled",
    flag_values = {":my_feature": "true"},
)
```

1. Add helper function in `tools/bazel/features/features.bzl`:

```python
def if_my_feature_enabled(if_true, if_false = []):
    return select({
        "//tools/bazel/features:my_feature_enabled": if_true,
        "//conditions:default": if_false,
    })
```

1. Use in BUILD files:

```python
load("//tools/bazel/features:features.bzl", "if_my_feature_enabled")

cc_library(
    name = "my_lib",
    srcs = if_my_feature_enabled(["feature_impl.cpp"]),
    deps = if_my_feature_enabled(["@feature_dep//:lib"]),
)
```

## Troubleshooting

### Qt5 not found

```bash
# Check Qt5 installation
dpkg -l | grep qt5
pkg-config --modversion Qt5Core

# Re-run feature detection
./tools/scripts/detect_bazel_features.sh --force
```

### OpenGL not found

```bash
# Install OpenGL development packages
sudo apt install libgl1-mesa-dev libglu1-mesa-dev freeglut3-dev

# Re-run feature detection
./tools/scripts/detect_bazel_features.sh --force
```

### Build cache issues

```bash
# Clear Bazel cache
bazel clean --expunge

# A disk cache is not configured by the repository; if your
# ~/.bazelrc or .bazelrc.user sets --disk_cache, remove that directory too
```

### Query available targets

```bash
# List all targets
bazel query //...

# List library targets
bazel query //libs/...

# Show dependencies
bazel query 'deps(//libs/lsd:lib_lsd)'

# Show reverse dependencies
bazel query 'rdeps(//..., //libs/utility:lib_utility)'
```

## Type Stubs (.pyi)

Type stubs are generated **automatically at build time** using `pybind11-stubgen`.
Each extension a `project_pybind_module()` call (`tools/bazel/pybind.bzl`) defines
gets a corresponding `.pyi` file generated as a Bazel genrule — no manual steps
or committed files needed.

### How It Works

The stub generation pipeline is defined in `tools/bazel/pybind.bzl`:

1. Bazel builds the `.so` extension module
2. A genrule runs `pybind11-stubgen` inside the sandbox with the `.so` on `sys.path`
3. The resulting `.pyi` file becomes a Bazel output available to downstream targets
4. The wheel target (`//python:lsfm_wheel`) automatically includes all generated stubs

Cross-module dependencies (e.g., `le_edge` imports `le_imgproc` at load time) are
handled via the `stub_deps` parameter, which adds the dependent `.so` files to the
import path during stub generation.

### Build Stubs

```bash
# Stubs are built automatically with the bindings
bazel build //libs/...

# Or build individual stubs explicitly
bazel build //libs/imgproc/python:le_imgproc_pyi
```

### IDE Support

Generated stubs are not committed to the repository.
`python3 -m tools.ci.targets run bindings-env` builds
every extension, copies it and its stub into the gitignored `build/bindings/`, and
names that directory, and `python/`, in the `.venv` (`tools/bazel/python/bridge.py`), so pytest,
mypy, notebooks and an editor on the `.venv` import `le_*` modules with full
types. The `test-py` and `typecheck-py` checks run it first. VS Code's
`python.analysis.extraPaths` names `build/bindings` too.

## Python Wheel Package

The Python bindings can be packaged as a pip-installable wheel file (`.whl`).
The wheel contains all 8 native extension modules with statically linked C++ dependencies
(OpenCV, Eigen, etc.), so users only need `pip install`, no compiler.

### Build the Wheel

```bash
bazel build --config=release //python:lsfm_wheel
```

Without `--config=release` Bazel compiles without optimization, and the detectors
run several times slower. A release passes it. For a wheel with strict floating point,
build with `--config=safe` instead ([Build Modes](#build-modes)).

The output file is at:

```
bazel-bin/python/lsfm-0.0.0-cp312-cp312-linux_x86_64.whl
```

### Wheel Contents

| Path | Description |
|------|-------------|
| `le_imgproc.so` + `.pyi` | Image processing module |
| `le_edge.so` + `.pyi` | Edge detection module |
| `le_geometry.so` + `.pyi` | Geometry primitives module |
| `le_gpu.so` + `.pyi` | CPU/CUDA backend policy, switched gradient, edge sources, frequency operators, line descriptors, line filters, line matchers, matcher and line detector, and calibration module |
| `le_eval.so` + `.pyi` | Evaluation framework module |
| `le_lsd.so` + `.pyi` | Line segment detection module |
| `le_lfd.so` + `.pyi` | Line feature descriptor / matcher module |
| `le_algorithm.so` + `.pyi` | Post-processing, optimization, presets module |
| `lsfm/__init__.py` | Python package with lazy re-exports |
| `lsfm/data.py` | TestImages utility for dataset access |
| `lsfm/notebook.py` | Helpers for Jupyter notebooks |
| `lsfm/reconstruction.py` | Stereo line reconstruction helpers |
| `lsfm/synthetic/` | Synthetic scenes with ground truth for 3D reconstruction |
| `lsfm/py.typed` | PEP 561 type-checking marker |

### Install the Wheel

```bash
# Install into a virtualenv
pip install bazel-bin/python/lsfm-0.0.0-cp312-cp312-linux_x86_64.whl

# Or with uv (faster)
uv pip install bazel-bin/python/lsfm-*.whl

# Force reinstall (after rebuilding)
pip install --force-reinstall bazel-bin/python/lsfm-*.whl
```

### Usage After Installation

```python
# Direct import (backward compatible)
import le_lsd
import le_edge

# Via namespace package
from lsfm import le_lsd, le_edge, le_geometry

# Utilities
from lsfm.data import TestImages
```

### Distribute to Other Machines

The wheel is one `.whl` file that can be copied to another Linux x86_64 machine that
meets the requirements below:

```bash
# Copy the wheel
scp bazel-bin/python/lsfm-*.whl user@server:/tmp/

# Install on target machine (no build tools needed)
ssh user@server 'pip install /tmp/lsfm-*.whl'
```

**Requirements on the target machine:**

- Python 3.12 (matching the `cp312` ABI tag)
- Linux x86_64
- `numpy >= 1.24.0` and `Pillow >= 10.0.0` (installed automatically by pip)
- glibc 2.38 or newer for a wheel built on Ubuntu 24.04, as a release's is; on an
  older system such as Ubuntu 22.04 the modules do not load
- No C++ compiler, OpenCV or Eigen needed

### The CUDA Wheel

With `--//tools/bazel/features:cuda=true` the same target is another wheel, which
a release ships beside the CPU-only one:

```bash
bazel build --config=release --//tools/bazel/features:cuda=true //python:lsfm_wheel
# bazel-bin/python/lsfm-0.0.0+cu126-cp312-cp312-linux_x86_64.whl
pip install bazel-bin/python/lsfm-0.0.0+cu126-*.whl
```

- Its version ends in the CUDA toolkit it was built with, `+cu126` for 12.6. Both
  wheels are the distribution `lsfm`, so installing one replaces the other. Name the
  file you want: where pip chooses from a directory with both, it takes the CUDA one,
  whose version sorts higher.
- It holds no NVIDIA library. It requires NVIDIA's `nvidia-cuda-runtime-cu12`,
  `nvidia-cufft-cu12` and `nvidia-npp-cu12` from PyPI, about 540 MB, under
  [NVIDIA's license](LICENSES.md#the-cuda-wheel), and its modules load the
  libraries from there.
  The machine needs an NVIDIA driver to use the GPU and no CUDA toolkit; without a
  driver or a device the same wheel runs on the CPU.
- The requirements are for the toolkit `containers/packages/toolchain.env` pins
  (`nvidia_requires` in `python/BUILD.bazel`). A wheel built with another toolkit
  carries that one's suffix, requires no NVIDIA package and needs the toolkit's
  libraries on the machine.
- The kernels are compiled for the architecture of the CUDA build
  ([CUDA](#cuda)): on a newer GPU the driver compiles them on their first use,
  which takes a while once, and keeps the result.

`python3 -m tools.release.wheel_check <wheel> --cuda 12.6` installs it into an empty
environment and runs it ([Releases](development/release.md#the-cuda-wheel)). The
requirements are in
[the python-cuda-wheel spec](../openspec/specs/python-cuda-wheel/spec.md).

### The Contrib Wheel

`//python:lsfm_contrib_wheel` is a second wheel, `lsfm-contrib`, with algorithms that wrap
third-party code. The code is not MIT licensed, so it is not in `lsfm`:

| Module | Classes | License |
|--------|---------|---------|
| `le_lsd_contrib` | `LsdFGioi` | AGPL-3.0 or later |
| `le_lsd_contrib` | `LsdEDLZ` | BSD-style |
| `le_imgproc_contrib` | `SusanGradient` | Crown Copyright: research purposes only, must not be sold |
| `le_lsd_susan` | `LsdELSusan_f64` | Crown Copyright: research purposes only, must not be sold |

```bash
bazel build --config=release //python:lsfm_wheel //python:lsfm_contrib_wheel
pip install bazel-bin/python/lsfm-*.whl bazel-bin/python/lsfm_contrib-*.whl
```

Check each license before you use a module; the wheel carries their texts. `LsdFGioi` and
`LsdEDLZ` are one extension, so the AGPL applies to all of `le_lsd_contrib`.
`le_lsd_susan`, `LsdEL` with the SUSAN gradient, is an extension of its own, which
is not linked with the AGPL code. The wheel requires the `lsfm` wheel of the same
version, whose base classes it uses; the CUDA
wheel of that version serves too.

The wheel declares `LsdFGioi`, `LsdEDLZ` and `LsdEL SUSAN` as entry points of the
group `lsfm_analyzer.detectors`, so the web
[Line Analyzer](../python/lsfm_analyzer/README.md#detectors-of-installed-packages)
offers them where the wheel is installed. `//python:test_contrib_wheel` holds the
built wheels to this.

### The Line Analyzer Wheel

`//python:lsfm_analyzer_wheel` is `lsfm-analyzer`, the web Line Analyzer of
[`python/lsfm_analyzer`](../python/lsfm_analyzer/README.md): its Python package, the
page and the parameter presets, under MIT. It holds no extension module, so it is one
`py3-none-any` file for every platform. It requires the `lsfm` wheel of the same
version, `numpy`, `Pillow`, `tornado`, `anywidget` and `traitlets`, and adds the
command `lsfm-analyzer`, which starts the web server. Because of `lsfm`, it
installs only where that wheel does: CPython 3.12 on Linux.

```bash
bazel build --config=release //python:lsfm_wheel //python:lsfm_analyzer_wheel
pip install bazel-bin/python/lsfm-*.whl bazel-bin/python/lsfm_analyzer-*.whl
lsfm-analyzer
```

### Platform and Python Version

The `lsfm` and `lsfm-contrib` wheels are built for the CPython that `PYTHON_TAG` in
`tools/bazel/pybind.bzl` names (`cp312`, the interpreter `MODULE.bazel` pins), on
Linux x86_64 or aarch64, whichever machine builds them. Every wheel's version is
`0.0.0` from `.bazelrc`; a release passes `--define=PROJECT_VERSION=<version>`.

**Note:** Native `.so` modules are platform-specific. Cross-platform wheels require
rebuilding on each target platform.

### Target Definition

All wheel targets are defined in [`python/BUILD.bazel`](../python/BUILD.bazel).
They use `py_wheel` from `@rules_python//python:packaging.bzl`.

## Performance Tips

```bash
# Parallel builds (auto-configured)
bazel build --jobs=auto //...

# Disk cache: not set by the repository, add it to .bazelrc.user if wanted
build --disk_cache=~/.cache/bazel/line_extraction

# Keep going on errors
bazel build --keep_going //...

# Verbose build output
bazel build --subcommands //libs/utility:lib_utility
```

## Known Limitations

### System Dependencies

Qt5 and OpenGL are system dependencies, not hermetically built. This means:

- Builds may differ across machines with different Qt5/OpenGL versions
- For reproducible builds, use the development container (`containers/dev.Dockerfile`)

## API Documentation

```bash
python3 -m tools.ci.targets run docs-cpp   # writes build/doxygen/html/index.html
```

It runs Doxygen on the `Doxyfile` over the public headers under `libs/` and
fails on a malformed comment or on an undocumented declaration that
`tools/cpp/api-docs-baseline.txt` does not list. Doxygen is installed with
the rest of the C++ toolchain (`containers/packages/ubuntu-cpp.txt`).
[The C++ API reference](development/api-docs.md) has the details.

## Further Reading

- [Bazel Documentation](https://bazel.build/docs)
- [Bzlmod Migration Guide](https://bazel.build/external/migration)
- [Bazel Central Registry](https://registry.bazel.build/)
- [Setting up locally](development/local-setup.md)
- [WSL Setup](WSL.md)
