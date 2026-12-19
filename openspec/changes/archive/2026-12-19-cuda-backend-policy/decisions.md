# Decisions

## D-001 -- 2026-12-19 -- WP-001 The package and the choice -- accepted
What: an empty `LSFM_BACKEND`, `LSFM_MIN_PIXELS` or `LSFM_CUDA_DEVICE` is an error (`std::invalid_argument`), while an empty `LSFM_CALIBRATION`, `XDG_CONFIG_HOME`, `HOME` or `APPDATA` counts as unset.
Why: the spec says a variable "set to something else" throws, and a silent default for an exported but empty policy variable would hide the mistake the error exists to catch; the path variables are read by the platform in the other sense. The review found the split inconsistent; treating empty policy variables as unset is the alternative if CI scripts that export them empty are expected.
Reviewed: 2026-12-19 -- empty policy variable stays an error

## D-002 -- 2026-12-19 -- WP-002 The calibration -- accepted
What: a corrupt calibration file, or a missing file `LSFM_CALIBRATION` names, makes `BackendContext::detect` throw `std::runtime_error` in mode `auto`, on every call, instead of warning and falling back to `min_pixels`; mode `cuda` no longer reads the file at all.
Why: the review found that a bad file in mode `cuda`, the "force the GPU" override, stopped a program for a file it never used, which is now fixed by not reading it there. In mode `auto` the error stays loud so a stale calibration cannot silently change which backend runs; a warn-and-fall-back rule is the alternative.
Reviewed: 2026-12-19 -- throw in mode auto

## D-003 -- 2026-12-19 -- WP-002 The calibration -- accepted
What: the per-user calibration path prefers `XDG_CONFIG_HOME`, then `HOME/.config`, then `APPDATA`, on every platform, and `save` writes the file in place, not through a temporary file and a rename.
Why: under Git Bash on Windows `HOME` is a POSIX path, so the per-user file would be looked for in a place no one wrote to and `APPDATA` is never consulted; the effect is a calibration that silently does not apply. Preferring `APPDATA` under `_WIN32` and a rename-on-save are the alternatives, left for when a Windows GPU is measured.
Reviewed: 2026-12-19 -- accepted for now; revisit when a Windows GPU is measured
