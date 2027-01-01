# Releases

The `release` module cuts a release by hand, from the Actions tab: a tag, a
GitHub release with generated notes, and whatever the selected stacks ship.
Nothing is released on a push or on a schedule.

## Versions

A release is `YYYY.MM.DD.N`, tagged `v<version>`: the date it was cut, and a
counter that starts at 0 for each day. `v2026.01.05.0` is the first release
of that day, `v2026.01.05.1` the second. The date says how old a release is
at a glance, and the counter means a day can carry a fix without waiting for
the next one.

The version lives in the tag and in the artifacts built for it, never in a
committed file: every file that declares a version says `0.0.0`, and a
release stamps its own copy. So a release is never a commit, and nothing has
to be bumped, merged or reverted around one.

`tools/release/version.py` is the one place the scheme is defined:

```bash
python3 -m tools.release.version next      # today's next free version
python3 -m tools.release.version check 2026.01.05.1
python3 -m tools.release.version pep440 2026.01.05.1   # 2026.1.5.1
```

A wheel's file name carries the PEP 440 form, without leading zeros:
`v2026.01.05.1` ships `<package>-2026.1.5.1-py3-none-any.whl`.

## Cutting one

Run **Release** from the Actions tab, on the default branch. A run on any
other branch skips its job. Its inputs:

| Input | Default | Effect |
| --- | --- | --- |
| `version` | empty | the version to release; empty takes today's next free one |
| `draft` | off | saves the release as a draft, to edit its notes before publishing |
| `prerelease` | off | marks it a prerelease |

The run goes, in order:

1. **The version.** It is checked for its form, and refused if a tag or a
   draft release already has it.
2. **The CUDA wheel.** A job of its own on a GitHub-hosted runner installs the
   CUDA toolkit `containers/packages/toolchain.env` pins, builds the wheel with
   `tools/release/build.sh --cuda` and checks it with
   `tools/release/wheel_check.py`. The runner has no GPU, so nothing here runs
   on one: test the wheel of a commit on a GPU machine before releasing it
   ([below](#the-cuda-wheel)).
3. **The gate.** `make check`, on the commit being released, so a release
   never rests on a run that may have tested another tree.
4. **The files.** `tools/release/build.sh`, described below, which takes the
   CUDA wheel in, and `tools/release/wheel_check.py` on the CPU wheel.
5. **The release.** The tag on the commit, and the GitHub release with the
   files attached.

Nothing is published until every earlier step has passed. A step that fails
leaves no tag and no release, so the same version can be run again once the
cause is fixed.

The last three run in the `release` job, in the `release` environment, which
GitHub creates on the first run. To have every release wait for a person's
approval, add required reviewers to it under **Settings > Environments >
release**; the job then pauses before its first step, once the CUDA wheel is
built, until one of them approves it. The built wheel is kept for seven days, so
approve within them.

## What a release ships

| File | From |
| --- | --- |
| `<package>-<version>-py3-none-any.whl`, `<package>-<version>.tar.gz` | the Python package, built by `uv build` from an export of the commit, with the version stamped into the export's `pyproject.toml` |
| `<distribution>-<version>-<python>-<python>-linux_<cpu>.whl` | each wheel `project_pybind_wheel` defines, built by Bazel for speed, with `-O3` and fast-math (`--config=release`, [Build Modes](../BAZEL.md#build-modes)), and `--define=PROJECT_VERSION=<version>`, the make variable the macro reads (`.bazelrc` sets it to `0.0.0`) |
| `lsfm-<version>+cu<release>-<python>-<python>-linux_x86_64.whl` | the same `//python:lsfm_wheel`, built with CUDA |
| `lsfm_contrib-<version>-...whl` | the same way: the third-party algorithms that are not MIT licensed ([The Contrib Wheel](../BAZEL.md#the-contrib-wheel)) |
| `lsfm_analyzer-<version>-py3-none-any.whl` | the same way: the web Line Analyzer, pure Python ([The Line Analyzer Wheel](../BAZEL.md#the-line-analyzer-wheel)) |
| `SHA256SUMS` | the checksum of every wheel and source distribution above |

The build with CUDA (`tools/release/build.sh --cuda`) makes only the wheels it
changes, those whose version names the toolkit: the CUDA `lsfm` wheel. Every other
file comes from the build without CUDA.

Neither build changes the checkout, so a local run leaves the tree as it was.
To see what a release of `HEAD` would ship without releasing it:

```bash
make release-files                          # today's next free version
make release-files VERSION=2026.01.05.1     # into dist/release
```

### The CUDA wheel

The [CUDA wheel](../BAZEL.md#the-cuda-wheel) is the distribution `lsfm` too, so
installing one of the two replaces the other. To build it here, with the pinned
toolkit installed, and to try it on a machine with a GPU:

```bash
tools/release/build.sh --cuda 2026.01.05.1 build/release-cuda
python3 -m tools.release.wheel_check build/release-cuda/*.whl --cuda 12.6 --require-device
```

The check needs `uv` and PyPI. It installs the wheel into an empty environment and
fails if a module does not import, if an NVIDIA library comes from anywhere but the
installed packages, if a module needs any other library than a documented one, or if
the gradient or a frequency filter on the device differs from the CPU's. Without
`--cuda` it checks the CPU wheel, as the release does before it publishes.

## The notes

GitHub generates a release's notes from the pull requests merged since the
previous release, sorted into categories by label as `.github/release.yml`
lists them. The labels are the ones `pr-labeler.yml` applies from a pull
request's branch name and paths, so the notes sort themselves; see
[CI](ci.md#the-pull-request-labeler). A pull request labeled
`ignore-for-release` is left out, and so is one opened by Dependabot or by
GitHub Actions. `make ci-labels` creates `ignore-for-release` with the CI
labels.

`tools/quality/lint_contract_test.sh` fails on a category whose label
nothing applies, since that category would stay empty without a word.
