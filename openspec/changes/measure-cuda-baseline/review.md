# Review

## 2026-12-13 -- fresh-context reviewer (task loop) -- aae5a29.. -- WP-001 Compile the CUDA build in CI

Reviewer: Claude Opus (opus, high effort, profile guarded), read-only.

- fix: the workflow's `run:` steps ran as `bash -e` without `pipefail`, so a failed `grep` or `curl` before a pipe passed. Fixed: `defaults: run: shell: bash`.
- decide: the job keeps a hosted runner and `ci:self-hosted` skips it, against the spec's "every pull request". Recorded as D-006; the comment and `docs/development/ci.md`'s Runners section now give the real reason.
- fix: `docs/development/ci.md` and `docs/BAZEL.md` copied the CUDA version from the workflow. Fixed: both name the workflow's `CUDA_PACKAGE_VERSION` instead.
- fix: the `ci.md` row left out `.bazelversion` from the trigger paths. Fixed.
- decide: the Bazel cache is saved on `main` only, so runs on pull requests into `cuda` build cold. Recorded as D-007.
- decide: task 1.1 is ticked before its workflow run and its deliberate compile error are observed. Recorded as D-008.
- fix (maintainability): the workflow copies two steps of `.github/actions/setup` without saying why. Fixed: a comment states why the action is not used.
