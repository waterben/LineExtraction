# Proposal

## Why

The edge source on the GPU needs kernels of this repository's own: OpenCV's CUDA
modules have no non-maximum suppression over a direction map, no zero crossing
and no seed list. Today every CUDA call here goes through OpenCV, so no `.cu`
file of a package is compiled and no macro builds one. This change adds that
path and the two pieces every later kernel needs, device memory that is reused
from frame to frame and an ordered list of the marked pixels, so the changes
that follow add algorithms only.

## What Changes

- `MODULE.bazel` depends on `rules_cuda` directly, at the version the OpenCV
  module of the local registry already brings in, so nothing new is resolved.
- `project_cuda_library` (`tools/bazel/cuda.bzl`) compiles a package's
  `src/**/*.cu`. Without `--//tools/bazel/features:cuda=true` the target is
  incompatible and `//...` skips it; a library takes it through
  `if_cuda_enabled`.
- `lsfm::DeviceMemoryPool` (header `gpu/device_memory_pool.hpp`) is a
  `std::pmr::memory_resource` that keeps freed blocks of another resource and
  hands them out again, so a stage that asks for the same sizes and one
  alignment on every frame stops allocating after the first few. `lsfm::cuda_memory(device)` is the resource
  of a CUDA device's memory; without a device, and in a build without CUDA, every
  index is refused with `std::out_of_range`.
- `lsfm::device_nonzero_indices` (header `gpu/compaction.hpp`) lists the
  nonzero pixels of an 8-bit mask, computed on a CUDA device, as linear indices
  in row-major order: the order in which the CPU's `NonMaximaSuppression` fills
  its seeds. The kernel behind it takes device memory, for the stages that will
  call it without a copy.

Non-goals:

- No non-maximum suppression, zero crossing, threshold or hysteresis on the
  GPU, and no `EdgeSourceI`: those are the next changes.
- No backend choice for the compaction: it is a building block of a stage that
  chooses, not a stage.
- `SwitchedGradient` keeps its own `GpuMat` members and does not move to the
  pool.
- No change to a build without CUDA, to the local registry, or to a Python
  binding.
- No second OpenCV or CUDA version, and no HIP build.

## Question

Can a package of this repository compile, link and run its own CUDA kernels
under Bazel next to OpenCV's, with a build without CUDA unchanged? It is
answered by:

- `//libs/gpu/...` building and passing with the flag off on a machine with no
  CUDA toolkit;
- the same targets building with the flag on with CUDA 12.6, which CI's CUDA
  workflow does too;
- `test_compaction`'s and `test_device_memory_pool`'s device cases passing on a
  GPU. The session that writes this has none, so they are run on the owner's
  GTX 1060 (CUDA 12.6), on Linux and Windows, and on the RTX A3000 (CUDA 13).

## Impact

- Code: `MODULE.bazel`, `MODULE.bazel.lock`, `tools/bazel/cuda.bzl` (new),
  `libs/gpu` (two headers, their sources, two `.cu` files, two tests,
  `BUILD.bazel`, `README.md`).
- Dependencies: `rules_cuda` becomes a direct dependency at the version already
  locked; it is in the license ledger. The kernel uses Thrust, which is part of
  the CUDA toolkit's headers and is only reached with the CUDA flag; the
  ledger's row of the toolkit gains its name and license (Apache-2.0).
- Other work: matching on the GPU is built on a branch of its own and edits
  `libs/gpu/BUILD.bazel`, `libs/gpu/README.md` and `docs/BAZEL.md` too. The
  edits here are additions next to the existing lines.
- Documents made stale: `evaluation/performance/README.md` (why the
  architecture flag has its canonical name), `docs/BAZEL.md` (its paragraph on how a library compiles
  its `.cu` files names the bare rule), `libs/gpu/README.md` and
  `docs/LICENSES.md`. `README.md`,
  `libs/gpu/python/README.md`, `tools/bazel/features/README.md`,
  `docs/development/ci.md`, both GPU specs and
  `openspec/specs/tooling-cuda-build-ci/spec.md` stay accurate.
  Lister terms: `cuda_library`, `rules_cuda`, `.cu`, `if_cuda_enabled`.
- CI: `.github/workflows/cuda.yml` compiles the kernels, since `libs/` and
  `tools/bazel/` are among its paths. `cuda-gpu.yml` runs `test_cuda` alone, so
  it does not run the new device cases.

## Decisions

- A macro of its own file, `tools/bazel/cuda.bzl`, as the bindings have
  `pybind.bzl`: only a package with kernels loads `rules_cuda`.
- The kernels are a target beside the library, not part of it: `cuda_library`
  is a rule of its own, and the library's C++ files stay on `project_cc_library`
  with the strict warnings. nvcc's generated host code does not pass
  `-Wpedantic`, `-Wold-style-cast` and `-Weffc++`, so a kernel compiles with a
  smaller warning set.
- The pool is a `std::pmr::memory_resource` over another one: the standard
  interface needs no new vocabulary, a plain host resource stands in for the
  device in tests, and a HIP resource can take the CUDA one's place. The
  standard's own pool resources cannot serve: they write their bookkeeping into
  the memory they manage, which the host cannot do on a device.
- The pool holds at most as many blocks as were in use at the same time: when no
  free block is large enough, it frees the largest free one before it asks for a
  new one. A video whose seed count changes from frame to frame therefore does
  not grow it without bound.
- Compaction is `thrust::copy_if` with its scratch memory taken from the
  resource: it is stable, so the order is the CPU's, it is in every CUDA
  toolkit, and rocThrust is its HIP twin. A hand-written scan would be more code
  to prove on machines that are not at hand.
- `device_nonzero_indices` returns `std::vector<std::size_t>`, the type of
  `lsfm::IndexVector`, without `lib_gpu` depending on `lib_edge` for a typedef.
- Profile balanced, from the tier.
