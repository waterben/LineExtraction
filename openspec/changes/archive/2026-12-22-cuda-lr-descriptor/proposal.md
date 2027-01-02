# Proposal

## Why

The stereo and motion matchers describe a line by the gradient and the image on
its left and its right (`FdcGenericLR` with `GchGradImgInterpolate`, 40 values),
on one CPU thread: 11 ms for 1000 lines and 88 ms for 10000 lines of 20 to 180
pixels in a 1920x1080 image, measured with `-c opt` on a 4-core cloud machine.
The lines are independent of each other, which suits a GPU. `libs/gpu` already
switches the LBD descriptor and the matcher between the CPU and CUDA; this change
adds the left-right descriptor in the same way.

## What Changes

- `lsfm::SwitchedLrDescriptor` (header `gpu/lr_descriptor.hpp`, in `lib_gpu`)
  computes the left-right descriptors of a set of line segments from the two
  gradient images and the image, into one matrix with a descriptor per row. Per
  call it reports which backend ran and why.
- Its spec holds what `FdcGenericLR` takes: the offset of the first row from the
  line, the direction of the rows and the step along the line.
- Per call it asks `choose_backend` with the operation `lr.grad_img` and the
  number of positions the descriptors sample.
- On the GPU a kernel of this package (`src/lr_kernel.cu`) sums the gradient and
  the image along each row, in the order and precision of
  `GchGradImgInterpolate`, and the host turns the sums into descriptors with the
  code `GchGradImgInterpolate` runs, so the descriptors are the CPU's to the last
  bit.
- That shared code, where the rows of a line lie and the step from sums to
  values, moves from inside `GchGradImgInterpolate` to a class of its own in
  `lib_lfd`. The results of `GchGradImgInterpolate` do not change.
- `//libs/lfd:lib_lfd_lr` is a target of the generic descriptor headers alone, so
  `lib_gpu` still links no ARPACK, LAPACK or BLAS.
- `lsfm_gpu_calibrate` also times the descriptor at its descriptor counts.
- `le_gpu.SwitchedLrDescriptor` is the Python binding.
- A Google Benchmark target times the descriptor in each mode at 1000, 4000 and
  10000 lines.

Non-goals:

- No other helper of `GenericDescriptor.hpp`. Seven of the nine do not compile
  with the library's line type, and nothing uses the eighth, `GchImgMean`; the
  backlog gains an item for them.
- No other row count, row distance or alignment than the defaults of
  `GchGradImgInterpolate` (two rows per side, two pixels apart, gradient turned
  into the line's direction), which are its template parameters.
- No device-resident image or descriptor, and no `double` descriptors.
- No distance of the left-right descriptor on the GPU: it is the product of the
  distances of the two halves, which `SwitchedMatcher` does not compute.
- No caller of `FdcGenericLR` is switched to this class.

## Capabilities

### New Capabilities

- `gpu-lr-descriptor`: the left-right descriptor of line segments that follows
  the backend policy, its equality with the CPU descriptor, and its calibration.

### Modified Capabilities

None. The calibration requirements of the other operations stay true; the
command writes one more.

## Impact

- Code: `libs/gpu` (`include/gpu/lr_descriptor.hpp`, sources, a kernel, tests,
  benchmark, `calibrate.hpp`, `README.md`, `BUILD.bazel`), `libs/gpu/python`,
  `libs/lfd` (`GenericDescriptor.hpp`, `detail/grad_img_rows.hpp`,
  `BUILD.bazel`, a test).
- Dependencies: `lib_gpu` depends on `lib_lfd_lr`. No third-party dependency is
  added.
- License: none to record; `GenericDescriptor.hpp` is the project's own MIT code.
- Documents made stale: `libs/gpu/README.md`, `libs/gpu/python/README.md`,
  `docs/BAZEL.md` (the benchmark table, the calibration paragraph, the module
  table), `libs/lfd/README.md` (the generic descriptor's entry names the target),
  `docs/internal/backlog.md` (its generic descriptor item), `README.md` (the
  module table's `le_gpu` row). `evaluation/performance/README.md` gains the
  measured times. `docs/LICENSES.md`, `docs/development/ci.md`,
  `libs/lfd/python/README.md`, `tools/bazel/features/README.md` and the specs
  stay accurate.
  Lister terms: `--path libs/gpu --path libs/lfd/BUILD.bazel --path
  libs/lfd/include/lfd/GenericDescriptor.hpp --term GenericDescriptor --term
  FdcGenericLR --term SwitchedLbd --term lsfm_gpu_calibrate --term lib_lfd_lbd`.
- CI: `.github/workflows/cuda.yml` compiles the GPU path; the device cases skip
  without a device and run on the owner's GPU machines.

## Sequence

This is change 3 of 4 of the CUDA plan's M5: matching and the LBD descriptor are
done, and the stereo and motion filters on the GPU come after it.

## Decisions

- Only the helper the library uses goes to the GPU. The others would first have
  to be made to compile and given a test of their own, which is a change to
  `lib_lfd`, not to the GPU package.
- The device computes the row sums and the host the values from them, so the
  step exists once, in `lib_lfd`, as for the LBD descriptor.
- Equality is exact. The CPU walks each row by repeated addition and sums it
  serially, so one thread per row repeats it operation by operation, with
  separate multiplications and additions. A line has four rows, so thousands of
  lines give thousands of threads.
- The policy's size is the number of sampled positions, over all lines the steps
  along the line times four rows. It follows the CPU's time. The upload of the
  three images depends on the image size and is not in it; the calibration
  measures it at 1920x1080.
- The images are `short` gradients with a `uchar` image, what the detectors
  give, or all `float`, what `le_lfd` takes. Other combinations are refused.
- A line that is not finite, or whose rows reach beyond 2^24 pixels from the
  origin, is refused, as `SwitchedLbd` refuses it: the CPU code converts such a
  coordinate to `int` or stops advancing. A step that is not finite, not positive
  or gives more than 2^24 positions on a row is refused too.
- A call whose lines give no position, because the step exceeds the length of
  every line in whole pixels, runs on the CPU and gives what `FdcGenericLR`
  gives, not a number.
- A device error, running out of device memory included, falls back to the CPU
  and says so in the reason.
- Profile balanced: a kernel, a library class, a command and Python, with device
  code that needs a GPU to prove.
