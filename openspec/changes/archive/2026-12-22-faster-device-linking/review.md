# Review

## 2026-12-22 -- openspec-verify -- 3302615 -- no CRITICAL, 1 warning (CI on the merged state)

Mode `first`, by a fresh-context reviewer on c6b8eb4. After it came the wording of
the documents up to 3302615: the ratios of the CPU form and the runs the times are from.
Base `claude/fast-line-chains`, merged in.

**WARNING**

- CI's green `gate` covers cb13f02. The merges of the base after it bring code
  (`edge/nms.hpp`, `hysteresis.hpp`, `linking_kernel.cu`), so the pushed head needs
  its own green `gate` before the merge.

**SUGGESTION**

- The CPU edge stage on Windows was given as 27.19 ms at 1920x1080 for both commits.
  Checked against the saved output: both runs printed it.

**Checked**

- The numbers of the table, the ratios and the outcomes agree with the measured
  values; the linking takes at most half its former time everywhere.
- The code does what `libs/gpu/README.md` says, the replaced functions are gone, the
  key's bits fit; the record's Decision section is unchanged; no surviving file cites
  the change; the merges lost nothing.
- Reused: the GPU runs at cb13f02 on a GTX 1060, Linux and Windows. No GPU run covers
  the state with the base merged in; from reading, the chains use a suppression
  border of 1, which the new clamp leaves alone, and not the changed kernel.
- Not run: Bazel, `tsan`, `make check`; left to CI.
