# Tasks

## 1. WP-001 The parallel detector's rules, as a reference on the CPU

Depends: none
Touches: `libs/gpu/**`

- [x] 1.1 Split and fit given chains as `LsdCC` does
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChains.SplitAndFitEqualLsdCc` -- fails today because the header does not exist; it hands `LsdCC`'s own chains to the reference and compares the ranges exactly and the lines within the tolerance
  - Change: `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/src/line_rules.hpp`, `libs/gpu/src/line_chains.cpp`, `libs/gpu/tests/test_line_chains.cpp`
  - Validate: `bazel test //libs/gpu:test_line_chains`
  - Outcome: `bazel test //libs/gpu:test_line_chains` passed, with 34273 segments and 13391 splits equal to `LsdCC`'s and the lines within 2.7e-7 rad and 1.4e-4 px; `.venv/bin/python -m tools.cpp.doc_comments` on `line_chains.hpp` and `line_rules.hpp` and `.venv/bin/codespell` on the four files found nothing new
- [x] 1.2 Link edge pixels into ordered chains by local rules
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChains` -- fails today because nothing links; the cases cover a line, a staircase, a closed contour, a fork, a chain without a seed and a real image, on which every link joins neighbors and no pixel is used twice
  - Change: `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/src/line_rules.hpp`, `libs/gpu/src/line_chains.cpp`, `libs/gpu/tests/test_line_chains.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test //libs/gpu:test_line_chains`
  - Outcome: test-after; the linking rules were settled in the main conversation after the first ones broke diagonal edges (D-004). `bazel test -c opt //libs/gpu:test_line_chains`: 12 of 12 cases, among them 44 half planes and 5 circles that each give one chain. The cases fail when the straight step comes first on a diagonal, as two of them did before the change.

## 2. WP-002 Its accuracy against `LsdCC`, measured before any kernel exists

Depends: WP-001
Touches: `evaluation/performance/**`, `libs/gpu/**`

- [x] 2.1 Compare the reference with `LsdCC` on annotated images
  - Test: none -- a measuring program; the detectors and the accuracy measure it calls have their own tests
  - Change: `evaluation/performance/tools/compare_line_chains.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`, `libs/gpu/src/line_rules.hpp`, `libs/gpu/src/line_chains.cpp`, `libs/gpu/tests/test_line_chains.cpp`
  - Validate: `bazel run -c opt //evaluation/performance:compare_line_chains -- --help`, `bazel test //libs/gpu:test_line_chains`
  - Outcome: `bazel run -c opt //evaluation/performance:compare_line_chains -- --help` prints the usage; on York Urban at 10 pixels the pooled F1 against `LsdCC`'s is 0.0879 to 0.0854 with the default and 0.2148 to 0.2188 with the adaptive parameters, the recall 0.6646 to 0.6708 and 0.3560 to 0.3744; at 5 pixels the F1 is 0.0673 to 0.0653 and 0.1686 to 0.1721, the recall 0.5095 to 0.5131 and 0.2795 to 0.2946, all within the limits. `bazel test -c opt //libs/gpu:test_line_chains`: 12 of 12

## 3. WP-003 The same detector as CUDA kernels

Depends: WP-002
Touches: `libs/gpu/**`

- [x] 3.1 Find the reference's segments on a CUDA device, from the image to one download
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChainsOnDevice` -- fails today because there is no device path; the cases compare points, chains, ranges and lines with the reference over images, sizes and settings, a closed contour and an image without edges
  - Change: `libs/gpu/src/line_chains_cuda.cpp`, `libs/gpu/src/chain_kernel.hpp`, `libs/gpu/src/chain_kernel.cu`, `libs/gpu/src/segment_kernel.hpp`, `libs/gpu/src/segment_kernel.cu`, `libs/gpu/src/device_block.cuh`, `libs/gpu/src/compaction_kernel.cu`, `libs/gpu/include/gpu/detail/line_chains.hpp`, `libs/gpu/tests/test_line_chains.cpp`, `libs/gpu/README.md`
  - Validate: `bazel test --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_chains`
  - Outcome: test-after, written in the main conversation. `bazel test -c opt --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_chains //libs/gpu:test_compaction //libs/gpu:test_switched_lbd`: 3 of 3 targets, the device cases skipped for want of a device; without CUDA, `//libs/gpu:test_line_chains` passed. The bodies of the kernels, compiled for the host in a throwaway harness that visits the indices in random order, gave the reference's points, chains, ranges and lines to the last bit on 160 runs with 204823 segments, under ASan and UBSan. Beside `Change:`: `chain_types.hpp` and `device_line_chains.hpp` in `include/gpu/detail`, `chain_edges.hpp`, `index_steps.cuh`, `line_chains.cpp` and `line_rules.hpp` in `src`, since kernels cannot read OpenCV's headers and both paths share the thresholds; `device_block.cuh` came with the merge of `cuda` and only takes Thrust's allocator in.

## 4. WP-004 The timings and the design they support

Depends: WP-003
Touches: `evaluation/performance/**`, `docs/adr/**`, `docs/internal/backlog.md`

- [x] 4.1 Time the device against the reference and `LsdCC`, by stage
  - Test: none -- a measuring program
  - Change: `evaluation/performance/tools/compare_line_chains.cpp`, `evaluation/performance/BUILD.bazel`, `evaluation/performance/README.md`
  - Validate: `bazel build -c opt --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //evaluation/performance:compare_line_chains`
  - Outcome: built and run with `--time 5` without CUDA here, and with CUDA on oxygen (GTX 1060) with `--time 50` three times each on Linux and Windows: 13.8 and 14.1 ms against `LsdCC`'s 56.6 and 52.8 at 1920x1080, 50.0 and 49.9 against 229.0 and 215.9 at 3840x2160. At the same commit, 4e8fd46, `//libs/gpu:all` and `//evaluation/performance:test_cuda` passed there on both systems with `LSFM_REQUIRE_CUDA_DEVICE=1`, 15 of 15 targets, and the device's lines equal the reference's with a deviation of 0 over 172749 segments
- [x] 4.2 Record the design of the detector and what building it still takes
  - Test: none -- documentation
  - Change: `docs/adr/0100-link-edge-pixels-in-parallel.md`, `docs/adr/README.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
  - Outcome: `adr-check` passed; the record is `Proposed`, since it waits for a person like the decisions it rests on
