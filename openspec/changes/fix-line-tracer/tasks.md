# Tasks

## 1. WP-001 Trace the edge a line runs along

Depends: none

- [ ] 1.1 Search for edge pixels across the line, inside the image
  - Test: `libs/edge/tests/test_line_tracer.cpp::LineTracerTest.FindsAnEdgeBesideTheLine` -- fails today because the search runs along the line; covers x- and y-major lines in both directions, an edge 1 and 2 pixels to either side, `edge_Search_steps` 0 and an edge farther away than the steps, which both find nothing, the nearest of two edges, a diagonal, and that points match indexes, for the binary and both direction map traces; also `LineTracerTest.StaysInsideTheImage`, which traces lines along and beyond every border, segments as well as lines, for `edge_Search_steps` 0, 2 and 10, on images down to 1 x 1, and `LineTracerTest.FollowsALineAcrossTheWholeImage`, which expects every pixel of a full-width and a full-height edge once
  - Change: `libs/edge/include/edge/line_tracer.hpp`, `libs/edge/tests/test_line_tracer.cpp`
  - Validate: `bazel test //libs/edge/... //libs/lsd/...`, `bazel test '--per_file_copt=libs/edge/tests/.*@-fsanitize=address' --linkopt=-fsanitize=address //libs/edge:test_line_tracer` (AddressSanitizer over the header code alone, so OpenCV is not rebuilt)
- [ ] 1.2 Give a traced segment its line's number as id, not as flags
  - Test: `libs/edge/tests/test_line_tracer.cpp::LineTracerTest.NumbersSegmentsByLine` -- fails today because the number lands in the flags; three lines, one of them with a gap that gives two segments, for each trace
  - Change: `libs/edge/include/edge/line_tracer.hpp`, `libs/edge/tests/test_line_tracer.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/edge/... //libs/lsd/...`
- [ ] 1.3 Follow an edge of either contrast with the direction map
  - Test: `libs/edge/tests/test_line_tracer.cpp::LineTracerTest.FollowsBothContrasts` -- fails today for the 8-direction tracer; every direction 0 to 7 on a line of its orientation, with normals both ways, for tracers of 4 and 8 directions, for all `traceDirmap` overloads; a pixel at 90 degrees to the line and one the direction map marks -1 stop the search
  - Change: `libs/edge/include/edge/line_tracer.hpp`, `libs/edge/tests/test_line_tracer.cpp`
  - Validate: `bazel test //libs/edge/... //libs/lsd/...`
- [ ] 1.4 Keep the two edge sources of `LsdLdES` in step
  - Test: `libs/lsd/tests/test_lsd_ld.cpp::LsdLdTest.SeparateEdgeSourceSharesNamedValues` -- fails today because a value set by name or through either options constructor reaches one source only; and `LsdLdTest.SeparateEdgeSourceReturnsTheTracedMaps`, which gives the two sources different thresholds through `edgeSource()` and `lineDetector()`; the tests that set `hough_rho` to 1 use the default instead, and the flags test covers both contrasts
  - Change: `libs/lsd/include/lsd/lsd_ld.hpp`, `libs/lsd/tests/test_lsd_ld.cpp`, `docs/internal/backlog.md`
  - Validate: `bazel test //libs/lsd/...`
