# python-cuda-wheel Specification

## Purpose
The `lsfm` Python wheel built with CUDA: how it names its toolkit, where it gets
NVIDIA's libraries from, and what is checked before a release publishes it beside
the CPU wheel.

## Requirements

### Requirement: A CUDA build of the wheel is named after its toolkit

The `lsfm` wheel built with `--//tools/bazel/features:cuda=true` SHALL carry the
version of the CUDA toolkit it was built with as the local part of its version,
`+cu<major><minor>`. The wheel built without the flag MUST keep its version,
its requirements and its library search path unchanged.

#### Scenario: A CUDA 12.6 build

- **WHEN** the wheel is built with CUDA 12.6 and `PROJECT_VERSION=2026.1.5.1`
- **THEN** its version is `2026.1.5.1+cu126`, in its file name and its metadata

#### Scenario: A build without CUDA

- **WHEN** the wheel is built without the flag
- **THEN** its version has no local part and it requires `numpy` alone

### Requirement: The CUDA wheel installs without a CUDA toolkit

The wheel built with the pinned toolkit SHALL require NVIDIA's runtime packages
for the libraries its modules link, and its modules SHALL load those libraries
from where the packages install them. The wheel MUST NOT contain an NVIDIA
library.

#### Scenario: A machine with neither a toolkit nor a GPU

- **WHEN** the wheel is installed with pip into an empty Python 3.12 environment on
  a machine with the system libraries the CPU wheel needs
- **THEN** every `le_*` module imports, every NVIDIA library in the process comes
  from that environment, and a gradient under the policy `auto` runs on the CPU

#### Scenario: A machine with a CUDA device

- **WHEN** the installed wheel computes a Sobel gradient and a Log-Gabor quadrature
  filter with the policy `cuda`
- **THEN** both run on the device, the gradient equals the CPU's, and the filter
  differs by at most a thousandth of its largest value

### Requirement: A release ships both wheels

The release workflow SHALL build the CUDA wheel against the toolkit
`containers/packages/toolchain.env` pins, on a hosted runner, and publish it with
the CPU wheel under the same version and in the same `SHA256SUMS`. A CUDA wheel
that fails to build, or either wheel failing its check, MUST stop the release
before anything is published.

#### Scenario: The CUDA wheel does not import

- **WHEN** the check of the built CUDA wheel fails
- **THEN** the release job does not start, and there is no tag and no release
