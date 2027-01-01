# Third-party license ledger

LineExtraction's own code is MIT licensed. This page lists every piece of
third-party code, every external dependency and every dataset the build or
the tools fetch, with its license, the evidence for it and what may depend on
it. Keep it current when a dependency, a vendored file or a dataset script is
added or removed.

## Rule

- Core libraries (`libs/*`, the `lib_*` targets), their Python modules
  (`le_*`) and the `lsfm` wheel use only permissive code: MIT, BSD, Apache-2.0,
  zlib, Boost, or MPL-2.0 used unmodified. The one exception is the CUDA wheel,
  the `lsfm` wheel built with `--//tools/bazel/features:cuda=true`
  ([below](#the-cuda-wheel)).
- Non-permissive code is allowed for comparison, evaluation and testing when it
  is clearly marked and never a dependency of a core target. It lives under
  `third-party/contrib/` or `third-party/qplot/`, and the `libs/` wrappers
  around it are separate targets tagged `contrib`:
  `//libs/lsd:lib_lsd_contrib`, `//libs/imgproc:lib_imgproc_contrib`,
  `//libs/imgproc:lib_imgproc_susan`, `//libs/lsd:lib_lsd_susan`,
  `//libs/lsd/python:le_lsd_contrib`, `//libs/lsd/python:le_lsd_susan`,
  `//libs/imgproc/python:le_imgproc_contrib`.
- The `lsfm-contrib` wheel holds the contrib modules whose terms allow passing them
  on: LSD, EDLines and SUSAN. Each module keeps its own license, and
  `python/CONTRIB_NOTICES.txt` in the wheel states them. The MATLAB Coder
  output is in no wheel.
- The `lsfm` wheel carries the notices of the code it contains: every library
  linked into its modules is listed with its license in
  `python/THIRD_PARTY_NOTICES.txt`. A wheel built with CUDA carries
  `python/CUDA_NOTICES.txt` too, for the code of the toolkit's headers.
- The `lsfm-analyzer` wheel holds LineExtraction's own code alone, under MIT: the
  Python package, its front end and the parameter presets. It requires the
  `lsfm` wheel of the same version, never the contrib one.
- Datasets and model weights are downloaded by scripts, never committed, and
  each script states the data's terms.

`tools/license_check.py` checks the first rule: it asks Bazel for the
transitive dependencies of every target under `//libs/...` that is not tagged
`contrib`, plus `//python:lsfm_wheel`, and fails if any of them is a
non-permissive target. It holds `//python:lsfm_analyzer_wheel` to the same
list. It also fails if `//python:lsfm_contrib_wheel` reaches the MATLAB Coder
output or the GUI components.

## Vendored code

| Path | Upstream | License | Evidence | May be used by |
|------|----------|---------|----------|----------------|
| `third-party/contrib/lsd_external/` `lsd_fgioi*` | LSD, Grompone von Gioi et al. | **AGPL-3.0** | File headers | `lib_lsd_contrib` and the `lsfm-contrib` wheel |
| `third-party/contrib/lsd_external/` `lsd_edlz*` | EDLines, Akinlar & Topal | BSD-style, citation requested | File headers. The code is Lilian Zhang's implementation as ported by M. Tamburrano and S. Fabri; its NFA functions are R. Grompone von Gioi's, who also released them under MIT (`binomial_nfa`) | `lib_lsd_contrib` and the `lsfm-contrib` wheel |
| `third-party/contrib/imgproc_external/include/susan_core.hpp` | SUSAN, S. Smith | **Crown Copyright, research use only, must not be sold** | File header; it may be passed on with the header intact | `lib_imgproc_susan`, `lib_imgproc_contrib`, `lib_lsd_susan` and the `lsfm-contrib` wheel |
| `third-party/contrib/matlab_coder/` | MATLAB Coder output of P. Kovesi's phase congruency | Academic (MATLAB Coder) | Component README | `lib_imgproc_contrib` only |
| `third-party/qplot/` | QCustomPlot, E. Eichhammer | **GPL-3.0** | Component README | `apps/line_analyzer` only |
| `third-party/qplot3d/` `qwt3d_*` | QwtPlot3D 0.2.7, M. Bieber, altered | zlib | `COPYING` of that release (files carry no header) | `apps/line_analyzer` only |
| `third-party/qplot3d/` `gl2ps.*` | GL2PS, C. Geuzaine | LGPL-2.0+ or GL2PS License | File header, `COPYING.LGPL`, `COPYING.GL2PS` | `apps/line_analyzer` only |

The Kernel-based Hough Transform (KHT, GPL-3.0) was removed: nothing used it.

## Own code derived from published work

These files carry LineExtraction's MIT header. Whether that is right depends on
whether they are reimplementations or adaptations of someone else's source.

| File | Derived from | Status |
|------|--------------|--------|
| `libs/imgproc/include/imgproc/pc_lgf.hpp`, `pc_sqf.hpp`, `quadratureLGF.hpp` | Kovesi's phase congruency method | Reimplementation of the published method in C++; no copied code found. Kovesi's MATLAB code is under an MIT-style license, so even an adaptation would be compatible. |
| `libs/lfd/include/lfd/FeatureDescriptorLBD.hpp`, `libs/lfd/include/lfd/detail/lbd_bands.hpp`, `libs/gpu/src/lbd_kernel.cu` | Lilian Zhang's `LineDescriptor.cpp` | Adaptation, **BSD-3-Clause**; the notice is in each file. The license is the one in the OpenCV port by M. Tamburrano and S. Fabri, which names Zhang as copyright holder. Zhang's own release came without a license text. |
| `libs/edge/include/edge/nfa.hpp` | R. Grompone von Gioi's binomial NFA | Four functions of `NfaBinom` are adaptations, **MIT**; the notice is in the file. The same functions are part of the AGPL-3.0 LSD code, and their author released them separately as `binomial_nfa` under MIT. |
| `libs/imgproc/include/imgproc/morphological_gradient.hpp` | Robust color morphological gradient of Evans and Liu (IEEE TIP 2006) | Implementation of the published method, written from the publication. |
| `libs/lfd/include/lfd/PairwiseLineMatcher.hpp`, `GlobalRotationFilter.hpp` | Line matching method of Zhang and Koch (JVCIR 2013), with the spectral matching of Leordeanu and Hebert (ICCV 2005) | Implementation of the published method, written from the publications. |

## Bazel dependencies

| Module | Version | License | Notes |
|--------|---------|---------|-------|
| opencv | 4.12.0 | Apache-2.0 | |
| opencv_contrib | 4.12.0 | Apache-2.0 | Built without `OPENCV_ENABLE_NONFREE`, so the patented SURF is not compiled |
| libjpeg_turbo | (BCR) | IJG / BSD-3-Clause / zlib | Through OpenCV |
| libpng | (BCR) | libpng-2.0 | Through OpenCV |
| zlib | (BCR) | Zlib | Through OpenCV |
| lbfgspp (LBFGS++) | 0.4.0 | MIT | Header-only, pinned by commit; built against the eigen module below |
| cppoptlib (CppNumericalSolvers) | 2.0.0 | MIT | Header-only; only with `--//tools/bazel/features:cppoptlib=true` and in the line optimizer's test |
| eigen | 3.4.0 | MPL-2.0 | Used unmodified, header-only |
| pybind11 / pybind11_bazel | 3.0.1 | BSD-3-Clause | |
| cvnp | 1.0.0 | MIT | |
| nlohmann_json | 3.12.0 | MIT | |
| googletest | (BCR) | BSD-3-Clause | Tests only |
| google_benchmark | (BCR) | Apache-2.0 | Benchmarks only |
| rerun_sdk | 0.29.2 | MIT or Apache-2.0 | Examples only |
| qt5 (system) | 5.x | LGPL-3.0 / GPL / commercial | `apps/line_analyzer` only |
| CUDA toolkit (system) | 12.x | **NVIDIA CUDA EULA** | Only with `--//tools/bazel/features:cuda=true`, off by default; no file of it is in a released wheel ([the CUDA wheel](#the-cuda-wheel)) |
| Thrust and CUB (CCCL), from the CUDA toolkit's headers | with the toolkit | Apache-2.0; CUB BSD-3-Clause; parts BSL-1.0, BSD-3-Clause or Apache-2.0 WITH LLVM-exception | Header-only, compiled into `lib_gpu`'s kernels only with that flag |
| bazel_skylib, platforms, rules_cc, rules_cuda, rules_shell, rules_foreign_cc, rules_python | as in `MODULE.bazel` | Apache-2.0 | Build rules only; nothing of them is linked into a library or shipped |

### The CUDA wheel

A release ships a second `lsfm` wheel, its version ending in `+cu126`, built with
that flag. Its own code is MIT like the CPU wheel's. Its modules link NVIDIA's
shared libraries but the wheel contains none of them: it requires these packages,
which NVIDIA publishes on PyPI and `pip` installs from there.

| Package | Library | License |
|---------|---------|---------|
| `nvidia-cuda-runtime-cu12` | `libcudart` | **NVIDIA proprietary** (CUDA EULA) |
| `nvidia-cufft-cu12` | `libcufft` | **NVIDIA proprietary** (CUDA EULA) |
| `nvidia-npp-cu12` | `libnppc` and the `libnpp*` image libraries | **NVIDIA proprietary** (CUDA EULA) |
| `nvidia-nvjitlink-cu12` | none; `nvidia-cufft-cu12` requires it | **NVIDIA proprietary** (CUDA EULA) |

Whoever installs the wheel accepts NVIDIA's terms for them, and whoever passes
them on, in an image for example, needs to follow the terms too. The CPU wheel
requires none of them. The CUDA compiler puts code of the toolkit's headers into the
kernels: CUB, Thrust and libcu++, which are permissive ([above](#bazel-dependencies))
and whose notices the wheel carries (`python/CUDA_NOTICES.txt`), and NVIDIA's own,
under the CUDA EULA. The notices name the CCCL release of the pinned toolkit, so a
move to another toolkit release checks them again.

## Python environment

The uv environment (`pyproject.toml`, `uv.lock`) is a development environment,
not a dependency of a wheel. `ultralytics` (**AGPL-3.0**) and
`segment-anything` (Apache-2.0) are in the optional `segmentation` extra, used
only by `examples/notebooks/demo_pytorch_esd.ipynb`. The `lsfm` wheel itself
requires only `numpy` (BSD-3-Clause) and `Pillow` (MIT-CMU). The
`lsfm-analyzer` wheel requires `lsfm`, those two, `tornado`, `anywidget` and
`traitlets`.
The web server of
`lsfm_analyzer` (`python/lsfm_analyzer/server.py`) uses `tornado`
(Apache-2.0); the `lsfm` wheel does not require it. The notebook widget of
`lsfm_analyzer` (`python/lsfm_analyzer/widget.py`) uses `anywidget` (MIT) and
`traitlets` (BSD-3-Clause). `anywidget` requires `ipywidgets`, `psygnal`
(BSD-3-Clause), `typing-extensions` (PSF-2.0) and, through `ipywidgets`,
IPython with what it needs, all under BSD, MIT, ISC or Apache-2.0 licenses;
the `lsfm` wheel does not require them either.

## Development tools of the front end

Used to build and test the front end of `lsfm_analyzer`, in development and CI
only; nothing of them is shipped. The `static/viewer.js` that esbuild writes
holds the repository's own code.

| Package | Version | License | Pinned in | Used for |
|---------|---------|---------|-----------|----------|
| esbuild | 0.28.2 | MIT | `MODULE.bazel` (`esbuild_*`) | bundles `web/`, entered at `viewer.ts`, into the committed `static/viewer.js` |
| typescript | 6.0.3 | Apache-2.0 | `tools/typescript/package.json` | type-checks `web/` |
| playwright | 1.63.0 | Apache-2.0 | `pyproject.toml`, group `dev` | drives the page in the browser tests |
| pyee, greenlet | as in `uv.lock` | MIT; MIT and PSF-2.0 | `uv.lock` | what `playwright` requires |

The browser tests run the builds that `playwright install` downloads:
Chromium (BSD-3-Clause with parts under other licenses), Firefox (MPL-2.0) and
WebKit (LGPL-2.1 and BSD). They are fetched and run as programs, not committed,
linked against or shipped.

## Tools an evaluation script fetches

`evaluation/python/tools/point_matches.py` and `disk_descriptors.py` make input
files for `line_graph_benchmark`. `uv run --script` installs what their headers
name into an environment of its own, and the models download their weights. None
of it is committed, built by Bazel, part of a wheel or needed for any other
result.

| What | Version | License | Used for |
|------|---------|---------|----------|
| lomatch (LoMa) | 1.2.0 | MIT; its matcher Apache-2.0, from LightGlue | point matches |
| LoMa-B weights `commercial_loma_B.pt` | release `loma` | trained on commercially licensed data only, as its authors state | point matches |
| DaD, DeDoDe weights | as LoMa fetches them | MIT | keypoints and descriptors of LoMa |
| DINOv2 ViT-L/14 weights | as LoMa fetches them | Apache-2.0 | the DeDoDe descriptor |
| kornia | 0.10.0 | Apache-2.0 | DISK |
| DISK weights `depth-save.pth` | as kornia fetches them | Apache-2.0, the license of the DISK repository | segment descriptors |
| torch, torchvision | 2.16.0, 0.29.2 | BSD-3-Clause | both |
| opencv-python | 5.1.0.95 | Apache-2.0 | SIFT, epipolar geometry |
| numpy, pillow | 2.6.0, 13.0.0 | BSD-3-Clause, MIT-CMU | both |

## Datasets

None of these is committed. Each download script prints the terms it lists
here.

| Dataset | Fetched by | Terms |
|---------|------------|-------|
| ETH3D | `tools/scripts/setup_eth3d.sh` | **CC BY-NC-SA 4.0** (non-commercial) |
| Hypersim | `tools/scripts/setup_hypersim.sh` | CC BY-SA 3.0 |
| HPatches | `tools/scripts/setup_hpatches.sh` | No license stated; cite the sources |
| Middlebury Stereo 2014 | `tools/scripts/setup_mdb_dataset.sh` | No license stated; cite the papers |
| Wireframe | `tools/scripts/setup_wireframe.sh` | No dataset license stated |
| York Urban | `tools/scripts/setup_york_urban.sh` | No license stated |
| York Urban, every line marked (Cho, Yuille & Lee) | `tools/scripts/setup_york_urban_lines.sh` | No license stated; cite the papers |
| BSDS500 | `@bsds500` in `MODULE.bazel`, used by `//evaluation/performance` and `//evaluation/thesis` | Berkeley terms: non-commercial research and education |

"No license stated" means research use is customary but nothing grants
redistribution or commercial use. Check the source before publishing results
or shipping anything derived from the data.
