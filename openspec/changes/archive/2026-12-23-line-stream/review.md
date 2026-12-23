# Review

## 2026-12-23 -- openspec-verify -- f667515 -- first pass: no CRITICAL, 0 WARNING, 1 SUGGESTION

Mode `first` (0 earlier passes), against `origin/claude/line-chain-detector` 48fe7ba, which the branch contains. Read by the run itself; a fresh-context reviewer had read the code at 32de56b.

- `SUGGESTION` D-001 (no CUDA type in the interface), D-002 (a full stream refuses the frame) and D-003 (a Python binding now) are `defaulted`: no person has reviewed them.

Every scenario of the spec has a test: the order, the reuse of the caller's image, the early end, the bound, the refused input and the device errors in `test_line_stream`, the equality with `LsdChains` there on both backends, Python in `test_le_gpu`. That `pop` lets other Python threads run had no test; `test_line_stream_lets_other_threads_run_while_it_waits` holds it now, and it fails without the release.

Run at f667515 or on the same sources: 20 of 20 targets of `//libs/gpu/...` on the CPU, `test_line_stream` under ThreadSanitizer, `lint-py`, `lint-spell`, `lint-cpp`, `lint-yaml`, the format checks, `typecheck-py`. On oxygen (GTX 1060, CUDA 12.6) all 20 targets of the GPU workflow's command passed at af4dd9e on Linux and Windows; since then only documents, a Python test and the start of the latency command changed. The affected documents were read; none describes an old behavior. Left to CI: `make check` as a whole.

## 2026-12-22 -- fresh-context reviewer -- 32de56b -- the whole change

- `fix` `libs/gpu/src/chain_stream.cpp`: two threads that pop could take the same frame. Fixed: one pops at a time, with a test.
- `fix` `libs/gpu/src/device_derivatives.cpp`: OpenCV's filters waited for the whole device, the next upload included. Fixed: they run on a stream of their own.
- `fix` `libs/gpu/tests/test_line_stream.cpp`: no test for a push during a detection, an error's frame, the end with frames left, a region, and a device failure in the worker. Fixed.
- `fix` `libs/gpu/src/device_frame.cpp`: the header of the frame could outlive its memory when the size changed. Fixed: it is released first.
- `fix` `evaluation/performance/README.md`: the links to the results had no target until the times were measured. Fixed.
