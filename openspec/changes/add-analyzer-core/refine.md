# Refine

## 2026-12-26 -- architecture

Baseline: no package keeps analyzer state. The application does so in Qt widgets (`apps/line_analyzer/src/analyzer.cpp`), and presets and value descriptions are reachable through `le_algorithm` and `le_imgproc`.

- `ResizeOperator.apply` assigns a new image (`libs/imgproc/include/imgproc/image_operator.hpp`), which a NumPy caller never sees. The session uses `apply_copy` for every operator.
- The boundary is new and drawn by the ADR the change writes. No existing boundary moves, and no existing API changes.
- Uploaded image bytes are untrusted input: they are decoded by Pillow, whose decompression limit stays on, and the session never takes a file path from a request.

## 2026-12-26 -- readiness

- Dry red: the only existing test file is `test_le_imgproc.py`, and its new class does not exist, so nothing can pass on arrival.
- Checks: `bazel test` and `adr-check` run here.
- Grants: none, from workflow `standard`. No task needs a toolchain or dependency change.
- Testing mode: test-first.

Verdict: ready: unattended
