# Bazel Feature Flags

This directory contains the feature flags for conditional compilation: Qt5, OpenGL and CUDA.

## Available Features

### Qt5 Support

- **Flag**: `--//tools/bazel/features:qt5=true/false`
- **Default**: `false`
- **Description**: Enable Qt5-dependent libraries and applications
- **Affects**:
  - `//third-party/qplot:lib_qplot`
  - `//third-party/qplot3d:lib_qplot3d`
  - `//apps/line_analyzer:app_line_analyzer`

### CUDA Support

- **Flag**: `--//tools/bazel/features:cuda=true/false`
- **Default**: `false`
- **Description**: Build OpenCV with CUDA; needs a CUDA toolkit on the machine.
  An alias of `@opencv//:with_cuda`, so OpenCV and its callers always agree
- **Affects**:
  - `@opencv//:core` and, through it, everything that links OpenCV
  - `@opencv_contrib//:cudev`, `:cudaarithm`, `:cudafilters`, `:cudawarping`,
    `:cudafeatures2d`
  - `//libs/gpu`, whose CUDA paths exist only with the flag
  - `//evaluation/performance:eval_performance` and `:test_cuda`

### cppoptlib Line Optimizer

- **Flag**: `--//tools/bazel/features:cppoptlib=true/false`
- **Default**: `false`
- **Description**: Switch the line optimizer from LBFGS++ (box-constrained
  L-BFGS-B only) to cppoptlib, which also runs BFGS and conjugate gradient.
  Defines `LSFM_LINE_OPTIMIZER_CPPOPTLIB` for every target that depends on
  `lib_geometry_core`; `PrecisionOptimize`'s `search_strategy` selects the
  method there. `//libs/algorithm:test_line_optimizer` builds with cppoptlib
  whatever the flag says, so both backends are always tested
- **Affects**:
  - `//libs/geometry:lib_geometry_core` and everything that uses
    `geometry/line_optimizer.hpp`
  - the Line Analyzer's Precision Optimizer, whose search box offers BFGS,
    L-BFGS-B and CG

### OpenGL Support

- **Flag**: `--//tools/bazel/features:opengl=true/false`
- **Default**: `false`
- **Description**: Enable OpenGL-dependent features
- **Affects**:
  - `//third-party/qplot3d:lib_qplot3d` (requires OpenGL for 3D rendering)

### OpenCV Photo Module

- **Flag**: none — always enabled (requires opencv >= 4.12.0.bcr.1)
- **Description**: OpenCV photo module for advanced denoising
- **Affects**:
  - `FastNlMeansOperator` in `//libs/imgproc`

## Usage Examples

### Build everything (without optional features)

```bash
bazel build //...
bazel test //...
```

### Build with Qt5 support

```bash
bazel build --//tools/bazel/features:qt5=true --//tools/bazel/features:opengl=true //apps/line_analyzer:app_line_analyzer
```

### Build specific library tests

```bash
bazel test //libs/...
```

### Exclude Qt5 targets from tests

```bash
bazel test --build_tag_filters=-qt5 --test_tag_filters=-qt5 //...
```

## Configuration Files

You can create a `.bazelrc.user` file (git-ignored) to set your preferred defaults:

```bash
# .bazelrc.user
# Enable Qt5 by default on this machine
build --//tools/bazel/features:qt5=true
build --//tools/bazel/features:opengl=true

# Or disable Qt5 targets entirely
build --build_tag_filters=-qt5
test --test_tag_filters=-qt5
```

## Implementation Details

Features are implemented using:

- `bool_flag()` - Defines a boolean command-line flag
- `config_setting()` - Creates a condition that can be used with `select()`
- `select()` - Conditionally includes dependencies and sources
- Helper functions in `features.bzl` - Simplify conditional inclusion

## Adding New Features

To add a new feature flag:

1. Add a `bool_flag` and `config_setting` in `BUILD.bazel`:

```python
bool_flag(
    name = "my_feature",
    build_setting_default = False,
)

config_setting(
    name = "my_feature_enabled",
    flag_values = {
        ":my_feature": "true",
    },
)
```

1. Add a helper function in `features.bzl`:

```python
def if_my_feature_enabled(if_true, if_false = []):
    return select({
        "//tools/bazel/features:my_feature_enabled": if_true,
        "//conditions:default": if_false,
    })
```

1. Use it in your BUILD files:

```python
load("//tools/bazel/features:features.bzl", "if_my_feature_enabled")

cc_library(
    name = "my_lib",
    srcs = if_my_feature_enabled(["feature_impl.cpp"]),
    deps = if_my_feature_enabled(["@feature_dependency//:lib"]),
)
```

## Current Status

- ✅ Qt5: Configurable (disabled by default due to sandbox issues)
- ✅ OpenGL: Configurable (disabled by default)
- ✅ OpenCV Photo: Always enabled (BCR >= 4.12.0.bcr.1)
- ✅ CUDA: Configurable (disabled by default, needs a CUDA toolkit)

## Compiler Options

The packages under `libs/` take their warnings from the `project_cc_*` macros
in `tools/bazel/cc.bzl`; code outside `libs/` uses the derived sets in
`tools/bazel/copts.bzl`, such as `LE_COPTS`. [docs/BAZEL.md](../../../docs/BAZEL.md)
describes both.

### External Headers

External headers (OpenCV, Eigen) are treated as system includes (`-isystem`) via
a patched OpenCV module in the local registry (`opencv 4.12.0.bcr.1-LE`). This
means strict warnings like `-Weffc++`, `-Wconversion`, etc. only apply to your
code, not to external libraries.
