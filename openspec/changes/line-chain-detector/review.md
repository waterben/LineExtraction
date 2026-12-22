# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 5357b88 -- tasks 1.1, 2.1, 3.1 and the code of 2.2

- `fix` `libs/gpu/python/src/gpu_binding.cpp`: an array refused by `detect` left the lines of the earlier image in the detector. Fixed: they are cleared first, and the Python test holds it.
- `fix` `libs/gpu/python/tests/test_le_gpu.py`: the new tests stood after the block that runs the file as a script. Fixed: it is last again.
- `fix` `libs/gpu/include/gpu/lsd_chains.hpp` and the spec: neither said that an image as small as the kernel's reach runs on the CPU, and no test held it. Fixed in both, with a test.
- `fix` `libs/gpu/include/gpu/lsd_chains.hpp`: the comment on `FT` could be read as a fit in `float`. Fixed: the fitted lines are rounded to `float`.
- `fix` `libs/gpu/tests/test_lsd_chains.cpp`: the case for a refused setting did not look at the lines left. Fixed: it detects first and then expects none.
- `fix` `evaluation/performance/src/lsd.cpp`: the row runs on all cores beside rows on one thread, and its name did not say so. Fixed: `Lsd Chains CPU MT`, explained in the README.
