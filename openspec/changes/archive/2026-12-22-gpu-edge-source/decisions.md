# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: the class is `SwitchedEdgeSource`, not `GpuEdgeSource` as the backlog called it.
Why: the question was which name to give a source that picks its backend per image; the package's gradient is `SwitchedGradient` for the same reason.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: a derivative whose response can exceed 27 145, such as Sobel 7, runs on the CPU in every mode, and `lib_edge`'s NMS is left as it is.
Why: the question was what to equal where the CPU's `int` products overflow; that result is undefined, and widening the CPU's arithmetic changes a library this change only reads.

## D-003 -- 2026-12-22 -- proposal -- defaulted
What: no calibration operation is measured for the edge source yet, so mode `auto` starts the device at `min_pixels`, 4 000 000 pixels by default.
Why: the question was whether to add the measurement here; the benchmark change after this one measures all edge stages on the same machines.

## D-004 -- 2026-12-22 -- 1.2 -- defaulted
What: the tests were written with the code, not seen failing first, although the change runs on `testing: tdd`.
Why: the question was whether to stage a red step; every case compares with the CPU edge source, which existed before, and the first run on a GPU did fail on a wrong expectation of the test.
