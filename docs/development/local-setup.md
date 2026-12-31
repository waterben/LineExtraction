# Setting up locally

Two paths, both producing the same toolchain. Pick by what you already have.

| Path | Use it when | Command |
| --- | --- | --- |
| Dev container | You use an editor with dev container support and want no host setup | Open the repository in the container |
| Native or WSL | You want the toolchain on your own machine, editors and all | `bash tools/dev/bootstrap.sh` |

Whichever you pick, `make doctor` reports what is installed against what is
pinned, and `make check` is the full gate, exactly as CI runs it.

This repository keeps no Makefile, so each `make <target>` this guide names
is the command `.agents/project.toml`'s `[commands.make]` table maps it to,
and `python3 -m tools.ci.targets run <target>` runs it; that table lists
every target. The build itself is plain Bazel.

## The toolchain

| Tool | Why |
| --- | --- |
| `make` | The canonical command surface |
| `uv` | Python, its environment and its lockfile, for the repository's tools and every Python package |
| `shellcheck` | Shell linting; part of `make lint` |
| `actionlint` | Workflow linting; part of `make lint` and the pre-commit pass |

Node runs the pinned OpenSpec CLI, which `make setup-openspec` installs and
`make openspec ARGS=...` runs, and the TypeScript compiler that checks the
types of the Line Analyzer's front end (`tools/typescript`), which
`make setup-deps` installs and `make web-check` runs.

The C++ stack adds Bazel and buildifier to the toolchain file, and three
packages from Ubuntu 24.04's own archive, listed in
`containers/packages/ubuntu-cpp.txt`: `g++`, `clang` and `gdb`. The image,
`tools/dev/bootstrap.sh` and CI install that one list. clang-format and
clang-tidy are not in it: `uv.lock` pins both at LLVM 21.1.6, and
`make format-cpp`, `make format-check-cpp` and `make typecheck-cpp` run them
from the `.venv` `make setup` creates, so every machine formats and analyzes
as CI does, whatever LLVM its distribution ships.
A Claude Code cloud session's setup installs the packages of that list that
are missing.
Its proxy refuses some GitHub source archives, so the setup also runs
`make prefetch-cpp`: it rebuilds each such archive from a git clone and puts
it into Bazel's repository cache only once it matches its recorded integrity.
Bazel is the release binary itself, at the version `.bazelversion` also
names, so nothing downloads another Bazel on first use. A host's own Bazel
settings -- a disk cache, a feature flag, `build --config=clang` -- go in the
ignored `.user.bazelrc`, which `.bazelrc` reads last.

The same list carries `doxygen`, which `make docs-cpp` runs to write the
API reference ([The C++ API reference](api-docs.md)).

`make compile-commands` writes `compile_commands.json` for clangd from
Bazel's own compile actions; run it again after adding a package. The VS
Code configuration "C++: debug a Bazel target (gdb)" builds every package
with `--config=debug` and starts the target you name under gdb.

Bazel builds and tests the Python bindings against its own hermetic CPython,
the version `.python-version` names, which it downloads on first use.
`make bindings-env` makes them importable from the uv environment as well: it
copies each extension and its `.pyi` stub into the gitignored
`build/bindings/` and names that directory, and `python/`, in a `.pth` file in
the `.venv`, which `uv sync` leaves alone. Recreating the `.venv` removes it; running the
target again restores it.
`make bindings-env` makes each extension importable from the uv
environment.
To try a wheel by hand, `make wheel` and install the file it names into any
virtualenv on that Python version.

Every version, and a SHA256 per architecture for every downloaded tool,
lives in **`containers/packages/toolchain.env`** and nowhere else.
`tools/dev/install-tools.sh` is the one installer: the dev container's image,
`tools/dev/bootstrap.sh`, CI's setup action and a Claude Code cloud session
all call it, it reads the pins from that file, and it verifies each archive
against its checksum before unpacking it. Python's version is also in
`.python-version` and Node's major in `.nvmrc`, because editors, `uv` and
CI read those directly; `tools/quality/lint_contract_test.sh` holds both to
the toolchain file and fails on a version literal anywhere else. Bumping a
tool means changing its version and checksum lines together.

## Dev container

`.devcontainer/devcontainer.json` builds `containers/dev.Dockerfile`, which
installs every pinned tool, and then runs `make setup` before handing you
the terminal. `waitFor` is set to that command deliberately -- without it
the editor releases the UI early and your first run hits a missing
dependency.

On every start, `.devcontainer/on-start.sh` hooks
`tools/dev/shell-profile.sh` into the container's `~/.bashrc`: a git-aware
prompt, the project's virtualenv on `PATH`, and shell history kept in a
named volume, so it survives a rebuild. A second named volume holds the
container user's caches.

The container is deliberately not given the host's Docker socket, `~/.ssh`
or credential files, `--privileged`, extra capabilities or host networking,
and `tools/quality/lint_contract_test.sh` keeps it that way. A container that
can reach the host's daemon or keys is not an isolation boundary.

## Native or WSL

```bash
bash tools/dev/bootstrap.sh
```

Ubuntu and WSL, x86_64 or arm64. It installs a few system packages with
`apt`, the pinned tools into `~/.local/bin`, runs `make setup`, and finishes
with `make doctor`. Every tool is skipped when the pinned version is already
on `PATH`, so rerunning it after a version bump upgrades only what moved.

One thing to know afterwards: `~/.local/bin` may not be on a non-login
shell's `PATH`. The script exports it for its own run; add it to your shell
profile for later ones. `tools/dev/shell-profile.sh` can be sourced from
your own `~/.bashrc` too, if you want the container's prompt and history on
the host.

## `make setup` and `make doctor`

`make setup` installs everything the gate needs from the committed
lockfiles, which is `make setup-deps`, and then the git hooks:

- `make setup-py` syncs the Python environment from `uv.lock`, with
  `--locked`, so a lockfile that no longer matches `pyproject.toml` fails
  instead of being rewritten;
- `make setup-openspec` installs the OpenSpec CLI pinned in
  `tools/openspec/package.json` from its lockfile, with its telemetry and
  update check switched off;
- `pre-commit install` adds the git hooks, which run a subset of the gate
  on each commit.
- `make bindings-env` then makes the C++ bindings importable from the
  `.venv`. It is a Bazel build, so it is in `make setup` but not in
  `make setup-deps`, which CI's setup action runs for every job.

`make doctor` prints each tool's pinned version beside the one on `PATH`
and marks it `ok`, `MISMATCH`, `MISSING`, or `BROKEN` -- on `PATH`, but its
version command fails or prints nothing, so the INSTALLED column names the
file it resolved to.
Below the tools it lists each system package of
`containers/packages/ubuntu-cpp.txt` as `ok` or `MISSING`, where `dpkg-query`
exists, and says it skipped the check elsewhere: a machine without one fails a
C++ target only when it runs, naming a binary rather than the package.
It is not part of `make check`:
a version mismatch is worth knowing about, not by itself a reason to fail a
run that otherwise passes. Run it when something behaves differently here
than in CI.

## What CI proves, and what it does not

The gate installs the pinned tools with the same installer, but it does not
build `containers/dev.Dockerfile`. `ci.yml`'s `dev-image` job does
(`make dev-image-check`). It is planned from `[jobs.dev-image]` when a change
reaches `containers/dev.Dockerfile`, `containers/packages/`, the files
directly under `tools/dev/` (its tests never reach the image),
`.devcontainer/` or `.dockerignore`, a draft without `ci:full` skips it, and
it runs `make setup-deps`, `make doctor` and a smoke run of the fast checks,
`make agents-check lint format-check`, inside the image (see
[CI](ci.md#the-dev-image)).
A change to anything else never rebuilds it.

What neither proves is the editor integration: the devcontainer's volumes,
extensions and `postCreateCommand` run only when someone opens it. If you
change `containers/dev.Dockerfile` or `.devcontainer/`, build the image
locally when you can:

```bash
docker build -f containers/dev.Dockerfile .
```

and say plainly in your summary if you did not.
