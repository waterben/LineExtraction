# Decisions

## D-001 -- 2026-12-22 -- proposal -- defaulted

What: the CUDA wheel requires NVIDIA's runtime packages from PyPI and contains no
NVIDIA library.
Why: bundling them would make the wheel hundreds of megabytes larger and make this
project a distributor of proprietary files. The price is that an installation
downloads about 370 MB from PyPI, or takes the packages from a mirror.

## D-002 -- 2026-12-22 -- proposal -- defaulted

What: both wheels are the distribution `lsfm`; the CUDA one has the local version
`+cu126`.
Why: they install the same files, so two distribution names could be installed over
each other. A local version cannot be uploaded to PyPI, where neither wheel is
published today; publishing there would need a second name.
