# Tasks

## 1. WP-001 A linking that visits what it has to

Depends: none
Touches: `libs/gpu/**`, `evaluation/performance/**`, `docs/adr/**`, `docs/internal/backlog.md`

- [x] 1.1 Claim with an atomic maximum and rank the unfinished pixels only
  - Test: `libs/gpu/tests/test_line_chains.cpp::LineChainsOnDevice` -- the cases are there and compare the device with the CPU form exactly; `LineChains.AForkKeepsTheClaimantTheRulesName` holds the order of the claimants
  - Change: `libs/gpu/src/chain_kernel.cu`, `libs/gpu/src/line_rules.hpp`, `libs/gpu/src/line_chains.cpp`
  - Validate: `bazel test -c opt --//tools/bazel/features:cuda=true --repo_env=CUDA_PATH=/usr/local/cuda-12.6 //libs/gpu:test_line_chains`
  - Outcome: the command built the kernels and passed, the device cases skipped for want of a device. The bodies of the kernels, compiled for the host in a throwaway harness that visits the indices in random order, gave the CPU form's points, chains, ranges and lines to the last bit on 160 runs with 204823 segments and 2081 closed chains, under ASan and UBSan
- [x] 1.2 Time it and correct what the documents say
  - Test: none -- documentation of a measurement
  - Change: `evaluation/performance/README.md`, `libs/gpu/README.md`, `docs/adr/0100-link-edge-pixels-in-parallel.md`, `docs/internal/backlog.md`
  - Validate: `python3 -m tools.ci.targets run adr-check`
  - Outcome: the command passed. On oxygen at cb13f02 the linking takes 4.7 ms instead of 10.2 at 1920x1080 and 9.1 instead of 39.8 at 3840x2160 (Linux, median of three runs), 3.8 instead of 10.3 and 8.6 instead of 41.8 on Windows (one run, its last seconds beside another job), so it takes at most half its former time everywhere. The device equals the CPU form there on both systems, 282 cases passed and 1 skipped in 16 targets
