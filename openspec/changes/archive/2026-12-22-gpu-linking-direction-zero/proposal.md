# Proposal

## Why

`lsfm::hysteresis_binary` stopped at an edge pixel of direction 0 that was not a
seed, and `SwitchedEdgeSource::hysteresis_binary` copied that on the device, so
that both backends agreed. The CPU function now follows every direction. The device
does not, so `hysteresis_binary`, and with it `LsdHough`, gives other results on the
GPU than on the CPU.

## What Changes

- On the device `hysteresis_binary` follows an edge pixel of every direction, 0
  included, as the CPU function does. Both maps now link the same pixels.
- The CPU suppression takes an `nms_border` of 0 and one that covers the image, so
  the switched source is tested with both. They still run on the CPU.

Non-goals:

- No device path for an `nms_border` below 1 or one that leaves no pixel.
- No change to `hysteresis`, to the zero crossings or to any CPU code.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gpu-edge-source`: `hysteresis_binary` links the pixels `hysteresis` links,
  instead of stopping at direction 0.

## Impact

- Code: `libs/gpu/src/linking_kernel.cu`, `libs/gpu/src/linking_kernel.hpp`,
  `libs/gpu/tests/test_switched_edge_source.cpp`.
- Dependencies: none.
- Documents: `openspec/specs/gpu-edge-source/spec.md` by this change's delta.
  `libs/gpu/README.md` does not mention direction 0 and stays accurate.
  Lister terms: `--path libs/gpu/src/linking_kernel.cu --term hysteresis_binary
  --term nms_border`.
- CI: the cases that compare the GPU with the CPU skip without a device. They are
  run by hand on a machine with a device, on Linux and on Windows.

## Decisions

- One rule for both maps: an edge pixel is one whose direction is 0 or more, or a
  seed. The kernel needs no parameter for the map until it writes the result.
- Profile balanced: the workflow's own; the change is small but alters a specified
  behavior.
