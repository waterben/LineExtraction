# Third-Party Contributions

This directory contains third-party code and auto-generated implementations that are **NOT** part of the main MIT-licensed LineExtraction codebase.

⚠️ **Important:** Code in this directory is subject to **different licenses** than the main project. Review individual subdirectory READMEs for licensing details before use, especially for commercial applications.

## Contents

### [`matlab_coder/`](matlab_coder/README.md)

**MATLAB Coder Generated Code - Academic License**

Auto-generated C++ code from MATLAB implementations of:

- Phase Congruency detection (Peter Kovesi)
- Log-Gabor filters
- Mathematical utility functions

**License:** Academic License (MATLAB Coder)
**Restrictions:** Academic use only, subject to MATLAB Coder license terms
**Used by:** `//libs/imgproc:lib_imgproc_contrib` (`pc_matlab.hpp`, `PCMatlab`)

[📄 Full Documentation](matlab_coder/README.md)

---

### [`lsd_external/`](lsd_external/README.md)

**External LSD Implementations - Mixed Licenses (AGPL, BSD-style)**

Research implementations of Line Segment Detection algorithms:

| Implementation | Authors | License | Notes |
|----------------|---------|---------|-------|
| **LSD** | Grompone von Gioi et al. | **AGPL v3.0** | ⚠️ Strong copyleft - source disclosure required |
| **EDLines Zero** | Akinlar & Topal | BSD-style | Citation required |

**Used by:** `//libs/lsd:lib_lsd_contrib` (`LsdFGioi`, `LsdEDLZ`) and the `le_lsd_contrib` Python module

[📄 Full Documentation](lsd_external/README.md)

---

### [`imgproc_external/`](imgproc_external/README.md)

**External Image Processing Algorithms - Various Copyrights**

Core algorithm implementations extracted from research papers:

| Implementation | Authors | License | Notes |
|----------------|---------|---------|-------|
| **RCMG** | Adrian N. Evans (U. Bath) | All rights reserved | No open-source license |
| **SUSAN** | Stephen Smith (FMRIB) | Crown Copyright | Research only, must not be sold |

**Used by:** `//libs/imgproc:lib_imgproc_contrib` (`RCMGradient`, `SusanGradient`) and the Python modules `le_rcmg_contrib` and `le_imgproc_contrib`

[📄 Full Documentation](imgproc_external/README.md)

## License Summary

| Component | License | Commercial Use | Source Disclosure | Citation Required |
|-----------|---------|----------------|-------------------|-------------------|
| `matlab_coder/` | Academic (MATLAB) | ❌ No | ⚠️ Depends | ⚠️ Check terms |
| `lsd_external/lsd_fgioi` | **AGPL v3.0** | ⚠️ Complex | ✅ Yes (network use) | ✅ Yes |
| `lsd_external/edlines` | BSD-style | ✅ Generally yes | ❌ No | ✅ Yes |

**Main LineExtraction:** MIT License ✅ (commercial-friendly, minimal restrictions)

## Who may depend on this directory

Core libraries and general tooling never link code from here. The wrappers in
`libs/` that need it are split into separate targets, and only comparison
tools (`apps/line_analyzer`), evaluation, examples and tests depend on those:

| Wrapper target | Headers | Links |
|----------------|---------|-------|
| `//libs/lsd:lib_lsd_contrib` (CMake `lib_lsd_contrib`) | `lsd/lsd_fgioi.hpp`, `lsd/lsd_edlz.hpp` | `lsd_external` |
| `//libs/imgproc:lib_imgproc_contrib` (CMake `lib_imgproc_contrib`) | `imgproc/rcmg.hpp`, `imgproc/susan.hpp`, `imgproc/pc_matlab.hpp` | `imgproc_external`, `matlab_coder` |
| `//libs/lsd/python:le_lsd_contrib` | Python `LsdFGioi`, `LsdEDLZ` | `lib_lsd_contrib` |
| `//libs/imgproc:lib_imgproc_susan` | `imgproc/susan.hpp` | `imgproc_external:susan` |
| `//libs/imgproc/python:le_imgproc_contrib` | Python `SusanGradient` | `lib_imgproc_susan` |
| `//libs/imgproc/python:le_rcmg_contrib` | Python `RCMGradient*` | `lib_imgproc_contrib` |

`//python:lsfm_contrib_wheel` packages `le_lsd_contrib` and `le_imgproc_contrib`.

Every one of these targets, and every test that uses them, carries the Bazel
tag `contrib`, so `bazel build //... --build_tag_filters=-contrib` and
`bazel test //... --test_tag_filters=-contrib` leave them out.

## Integration

Each subdirectory contains:

- `BUILD.bazel` - Bazel build configuration
- `CMakeLists.txt` - CMake build configuration
- `README.md` - Detailed licensing, authors, and usage information
- `src/` - Implementation files
- `include/` - Header files

Libraries are built with relaxed compiler warnings (auto-generated/external code):

```cmake
-Wno-old-style-cast
-Wno-conversion
-Wno-sign-conversion
-Wno-effc++
```

## Build

### Bazel (Primary)

```bash
# Build all contrib libraries
bazel build //third-party/contrib/...

# Build individual libraries
bazel build //third-party/contrib/matlab_coder
bazel build //third-party/contrib/lsd_external
```

### CMake (Legacy)

```bash
cd build
cmake --build . --target contrib_matlab_coder
cmake --build . --target contrib_lsd_external
```

## Usage in Code

### Bazel

```python
# In BUILD.bazel: depend on the wrapper target, not on contrib directly
deps = [
    "//libs/imgproc:lib_imgproc_contrib",
    "//libs/lsd:lib_lsd_contrib",
]
```

### CMake

```cmake
# In CMakeLists.txt
target_link_libraries(my_target
    lib_imgproc_contrib
    lib_lsd_contrib
)
```

## Commercial Use Warning

⚠️ **Before using in commercial or proprietary projects:**

1. **MATLAB Coder** (`matlab_coder/`):
   - Academic License restrictions apply
   - Contact MathWorks for commercial licensing
   - Consider alternative implementations

2. **AGPL Code** (`lsd_fgioi`):
   - Requires source code disclosure for network/service use
   - GPL-incompatible for many commercial applications
   - Contact original authors for commercial licensing
   - **Alternative:** Use other LSD implementations in `libs/lsd`

3. **Academic Licenses** (EDLines):
   - Review original license terms
   - Typically require citation in publications
   - May restrict commercial use without permission

4. **RCMG** (`imgproc_external/`):
   - "All rights reserved" — no open-source license granted
   - Contact Adrian N. Evans (University of Bath) for licensing

5. **SUSAN** (`imgproc_external/`):
   - Crown Copyright — research purposes only, must not be sold
   - UK Patent 2272285 (lapsed, but copyright remains)
   - Contact FMRIB Centre / Stephen Smith for commercial use

**Safe Alternative:** The main LineExtraction codebase (outside `third-party/contrib/`) is MIT-licensed and suitable for commercial use.

## Contributions

**Do not add code to this directory** unless:

1. It is third-party code with clear licensing
2. It cannot be integrated under MIT license
3. There are compelling technical reasons to include it
4. Proper attribution and documentation are provided

Prefer MIT-compatible alternatives when possible.

## References

- Main Project: [LineExtraction README](../../README.md)
- MATLAB Coder: [matlab_coder/README.md](matlab_coder/README.md)
- LSD External: [lsd_external/README.md](lsd_external/README.md)
- Image Processing External: [imgproc_external/README.md](imgproc_external/README.md)
- License FAQ: <https://choosealicense.com/>

---

**Questions about licensing?** Consult individual README files or contact the original authors of third-party code.
