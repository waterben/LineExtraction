# Review

## 2026-12-22 -- fresh-context reviewer (task loop) -- 1f171d7.. -- WP-001 and WP-002, without task 2.3

One review over both work packages, since the second was written while the first
compiled. Eight findings; all `fix` findings are fixed in the reviewed commit.

- `fix`, high: the check passed a wheel whose `le_lfd` needs the system's ARPACK,
  which the build machine has and a user's may not. The check now reports every
  library a module needs that is neither NVIDIA's nor on a short list, and the
  documents name ARPACK. Bundling it is in the backlog.
- `fix`, medium: NVIDIA libraries the pattern did not name, such as cuSPARSE, would
  have passed. The pattern names them; the spec no longer claims that the runner's
  search path lacks the toolkit.
- `fix`, medium: the CPU half of a release did not turn CUDA off, so a machine with
  a detected toolkit would have built the CUDA wheel twice. It does now.
- `fix`, low: an empty directory of prebuilt wheels was accepted. It is an error.
- `fix`, low: a comment of `cuda.yml` called its wheel the one a release ships; the
  release builds it optimized.
- `fix`, low: `toolchain.env` named one workflow that installs the toolkit.
- `fix`, low: `release.yml` ran a pipe without `pipefail`.
- `decide`, low: the CPU wheel is built without optimization. It was so before this
  change and stays so; the backlog has it, with a measurement.

Not confirmed by reading: that the CPU wheel builds on a machine without a toolkit,
which the pull request's gate shows, and that a hosted runner has the disk and time
for the optimized CUDA build.
