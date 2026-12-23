# Proposal

## Why

Four backlog items describe defects in the libraries' headers that no check
reports. Clang-tidy searches a header of another package as a system header, so
it hides about 160 findings. Five headers have compiler warnings that no build
shows, because no target with the libraries' flags includes them. Ten classes
call their own virtual members from a constructor, which is why a clang-analyzer
check is off. Five headers do not compile on their own.

## What Changes

- `tools/cpp/clang_tidy.py` analyzes the headers under the C++ roots in every
  source that includes them. A library vendored into the repository is a system
  one in the compile database, as a fetched dependency already is.
- The findings are fixed in the headers. `performance-enum-size` is switched off
  with its reason, and `clang-analyzer-optin.cplusplus.VirtualCall` is on, but for
  the tests of `libs/lfd`: ARPACK++ has such a call in its own header.
- The quadrature and phase-congruency filters and the four descriptor creators
  name the class whose member a constructor runs. Where a class of the repository
  overrides such a member, a setter still reaches it.
- `lineMatching.hpp`, `FeatureTools.hpp`, `camera_utilities.hpp`,
  `segment_sampler.hpp` and `lsd_edta.hpp` have a test that compiles them with
  the libraries' flags, and no warnings.
- `segment_sampler.hpp`, `magnitude.hpp` and the `lsd_edlz`, `lsd_ep` and
  `lsd_fgioi` headers parse on their own.
- Two results change. `StereoPreprocessor::isValid()` is false when the
  rectification fails, where it was always true. The samplers of
  `segment_sampler.hpp`, which never compiled, look along the normal of the
  line and leave no gap of twice the distance.

Not in this change: the findings of `doc-comments-baseline.txt` about missing
comments, and any value a filter, detector or matcher computes.

## Question

Can clang-tidy analyze every header the sources include without a finding, and
without a change to a value the libraries compute today? Yes means: the
clang-tidy gate passes without `system_include_paths`, and the existing C++ and
Python tests pass unedited beside the new ones.

## Impact

- Headers under `libs/`, new tests in `libs/edge`, `libs/imgproc`, `libs/lfd`,
  `libs/lsd` and `libs/utility`, `tools/cpp/`, `.clang-tidy`.
- Documents made stale: `docs/internal/backlog.md`.
- Lister terms: `system_include_paths`, `DEPENDENCY_HEADERS`, `VirtualCall`,
  `segment_sampler`, `isValid`

## Decisions

- Only the calls a constructor reaches are qualified, not every call as the
  backlog proposed: `PCSqf`, `PCLSqf` and `PCLSq` rely on a setter reaching
  their own `updateFilter()` and `create_kernels()`.
- `performance-enum-size` is switched off instead of fixed. A one-byte type makes
  an enumeration without a scope print as a character, and none of these is
  stored in bulk.
- A direction map holds small signed numbers in `char`. One helper,
  `directionIndex()`, turns a direction into an index instead of a `NOLINT` at
  each of 30 places.
- The interpolators keep rounding with `+ 0.5`, in one documented helper, since
  `std::lround` gives other values below -0.5.
- `third-party/` is not edited. Its headers have two findings of their own.
- Profile balanced: mechanical edits across many headers, with overrides that
  can break.
