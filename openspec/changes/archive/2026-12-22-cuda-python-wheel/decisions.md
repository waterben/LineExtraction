# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted

What: the CUDA wheel requires NVIDIA's runtime packages from PyPI and contains no
NVIDIA library.
Why: bundling them would make the wheel hundreds of megabytes larger and make this
project a distributor of proprietary files. The price is that an installation
downloads about 1.2 GB from PyPI, or takes the packages from a mirror.

## D-002 -- 2026-12-22 -- proposal -- defaulted

What: both wheels are the distribution `lsfm`; the CUDA one has the local version
`+cu126`.
Why: they install the same files, so two distribution names could be installed over
each other. A local version cannot be uploaded to PyPI, where neither wheel is
published today; publishing there would need a second name.

## D-003 -- 2026-12-22 -- WP-001 The CUDA wheel and its check -- defaulted

What: the wheel requires `nvidia-cublas-cu12` too, the largest of the packages.
Why: no code here calls cuBLAS, but OpenCV's `cudaarithm` compiles `gemm`, its one
user, in the same source file as the FFT that `le_gpu` needs, so `le_gpu.so` does not
load without the library. Building OpenCV without `HAVE_CUBLAS` would drop it. That
edits the local registry, which needs a person's permission here.
