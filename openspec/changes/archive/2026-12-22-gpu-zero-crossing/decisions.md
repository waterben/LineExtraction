# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted
What: only Laplacians from `uchar` to `short` have a device path; `float` ones are refused at compile time.
Why: the question was whether to accept results within a tolerance for `float`; the switched edge source promises equal results, and the order in which OpenCV adds the products of a `float` kernel depends on the CPU.

## D-002 -- 2026-12-22 -- proposal -- defaulted
What: `zc_base` stays as it is, although its test for a zero behind the right or lower neighbor reads that neighbor again for the right one.
Why: the question was whether to correct it on the way; that changes the edges the CPU finds. The backlog records it.

## D-003 -- 2026-12-22 -- proposal -- defaulted
What: the default constructor of `EdgeSourceLAPLACE` registers the source's options, as the other two do.
Why: the question was whether to leave it; without them a source made without arguments cannot be told to use the gradient, and nothing says so.

## D-004 -- 2026-12-22 -- proposal -- defaulted
What: the tests are written with the code, not before it.
Why: the question was whether to stage a red step; nearly every case compares with CPU code that exists, and the device cases cannot run red on a machine without a GPU.
