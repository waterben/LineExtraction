# Decisions

## D-001 -- 2026-12-13 -- proposal -- accepted
What: keep CUDA 13 in this change; WP-006 makes the OpenCV overlay's CUDA architecture settable (default 52) and measures the ZBook with CUDA 13, under a `toolchain` grant.
Why: CUDA 13 cannot compile for compute capability below 7.5, and the overlay hard-codes architecture 52.
Reviewed: 2026-12-13 -- answered in refine

## D-002 -- 2026-12-13 -- proposal -- accepted
What: record every GPU result from the default PTX build and from a native build for the card, each labeled.
Why: the default build runs compute 5.2 PTX compiled by the driver, which may understate a newer card.
Reviewed: 2026-12-13 -- answered in refine

## D-003 -- 2026-12-13 -- proposal -- accepted
What: the CUDA tests of tasks 2.2 and 3.5 are compiled by CI and first run on a GPU at oxygen in task 5.1.
Why: no session that runs the tasks has a GPU, so their red and green steps cannot be observed there.
Reviewed: 2026-12-13 -- answered in refine

## D-004 -- 2026-12-13 -- proposal -- accepted
What: WP-005 no longer depends on WP-001.
Why: the measurements need the benchmark code, not the CI job; the two share no path.
Reviewed: 2026-12-13 -- answered in refine
