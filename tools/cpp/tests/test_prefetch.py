"""tools/cpp/prefetch.py: when it rebuilds a source archive into Bazel's
repository cache and when it refuses, run against a stub `bazel` on a scratch
PATH and a local git repository standing in for the GitHub clone."""

from __future__ import annotations

import base64
import hashlib
import os
import shlex
import stat
import subprocess
from pathlib import Path

import pytest

from tools.ci import targets
from tools.cpp import prefetch

ROOT = Path(__file__).resolve().parents[3]

# Reads, in order: the log line, the repository cache, the fetch that passes
# once every digest in $STUB_NEEDS is cached and otherwise prints
# $STUB_FAILURE, and `mod show_repo`, which prints the file named for the
# repository in $STUB_DEFS. As Bazel does, the fetch takes a cached archive
# only beside an `id-<sha256 of its canonical id>` file, $STUB_ID naming it.
BAZEL = r"""#!/bin/sh
echo "$*" >> "$STUB_LOG"
case "$1" in
info) echo "$STUB_CACHE"; exit 0 ;;
fetch)
  ok=1
  for hex in $STUB_NEEDS; do
    entry="$STUB_CACHE/content_addressable/sha256/$hex"
    [ -f "$entry/file" ] && [ -f "$entry/id-$STUB_ID" ] || ok=0
  done
  [ "$ok" = 1 ] && exit 0
  cat "$STUB_FAILURE"
  exit 1
  ;;
mod)
  for last; do :; done
  cat "$STUB_DEFS/$last"
  ;;
esac
"""

# A git that must not run: a repository that is not a GitHub archive is
# named, never cloned.
GIT_MUST_NOT_RUN = '#!/bin/sh\necho "git $*" >> "$STUB_LOG"\nexit 99\n'

# The shape of a fetch failure that Bazel 9 prints when the proxy refuses a
# download, recorded from a refused `http_archive`, with the repository's
# name, the URL and the scratch paths filled in.
FAILURE = """\
INFO: Invocation ID: 0c908306-7fb6-4457-be57-a73d0eabc309
Loading: 0 packages loaded
Analyzing: target //:a (1 packages loaded)
WARNING: Download from {url} failed: class java.io.IOException Unable to tunnel through proxy. Proxy returns "HTTP/1.0 403 Forbidden"
INFO: Repo {name} defined by rule http_archive in @@bazel_tools//tools/build_defs/repo:http.bzl
ERROR: /out/base/external/bazel_tools/tools/build_defs/repo/http.bzl:203:45: An error occurred during the fetch of repository '{name}':
   Traceback (most recent call last):
\tFile "/out/base/external/bazel_tools/tools/build_defs/repo/http.bzl", line 203, column 45, in _http_archive_impl
\t\tdownload_info = ctx.download_and_extract(
Error in download_and_extract: java.io.IOException: Error downloading [{url}] to /out/base/external/{name}/temp1/archive.tar.gz: Unable to tunnel through proxy. Proxy returns "HTTP/1.0 403 Forbidden"
ERROR: com.google.devtools.build.lib.packages.RepositoryFetchException: no such package '@@{name}//host': java.io.IOException: Error downloading [{url}]: Unable to tunnel through proxy. Proxy returns "HTTP/1.0 403 Forbidden"
INFO: Elapsed time: 20.750s
INFO: 0 processes.
ERROR: Build did NOT complete successfully
"""

# `bazel mod show_repo` of a registry module repository (`urls`) and of a
# module extension's repository (`url`), as the two print them.
MODULE_DEFINITION = """\
## @@{name}:
# <builtin>
load("@@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")
http_archive(
  name = "{name}",
  urls = ["{url}"],
  integrity = "{integrity}",
  strip_prefix = "{prefix}",
)
"""
EXTENSION_DEFINITION = """\
## @@{name}:
# <builtin>
load("@@bazel_tools//tools/build_defs/repo:http.bzl", "http_archive")
http_archive(
  name = "{name}",
  url = "{url}",
  integrity = "{integrity}",
  strip_prefix = "{prefix}",
)
"""

URL = "https://github.com/example/demo/archive/refs/tags/v1.0.0.tar.gz"
PREFIX = "demo-1.0.0"
MODULE_REPO = "demo+"
EXTENSION_REPO = "demo_ext++internal_configure_extension+demo"


def _sri(digest: str) -> str:
    return "sha256-" + base64.b64encode(bytes.fromhex(digest)).decode("ascii")


def _id(canonical_id: str) -> str:
    """The name part of the cache's index file for a canonical id."""
    return hashlib.sha256(canonical_id.encode("utf-8")).hexdigest()


def _git(*args: str, cwd: Path) -> bytes:
    environment = {
        **os.environ,
        "GIT_AUTHOR_NAME": "t",
        "GIT_AUTHOR_EMAIL": "t@example.invalid",
        "GIT_COMMITTER_NAME": "t",
        "GIT_COMMITTER_EMAIL": "t@example.invalid",
        "GIT_AUTHOR_DATE": "2020-01-01T00:00:00Z",
        "GIT_COMMITTER_DATE": "2020-01-01T00:00:00Z",
    }
    return subprocess.run(
        ["git", *args], cwd=cwd, env=environment, check=True, capture_output=True
    ).stdout


class Session:
    """A scratch PATH, repository cache and definitions, and one local
    repository tagged `v1.0.0` that `https://github.com/example/demo.git`
    is redirected to."""

    def __init__(self, root: Path, monkeypatch: pytest.MonkeyPatch) -> None:
        self.bin = root / "bin"
        self.bin.mkdir()
        self.cache = root / "cache"
        self.defs = root / "defs"
        self.defs.mkdir()
        self.log = root / "log"
        self.log.write_text("", encoding="utf-8")
        self.failure = root / "failure.txt"
        origin = root / "origin"
        origin.mkdir()
        _git("init", "--quiet", "--initial-branch=main", cwd=origin)
        (origin / "hello.txt").write_text("hello\n", encoding="utf-8")
        _git("add", "hello.txt", cwd=origin)
        _git("commit", "--quiet", "-m", "first", cwd=origin)
        _git("tag", "v1.0.0", cwd=origin)
        self.archive = _git(
            "-c",
            "tar.tar.gz.command=gzip -cn",
            "archive",
            "--format=tar.gz",
            f"--prefix={PREFIX}/",
            "v1.0.0",
            cwd=origin,
        )
        self.digest = hashlib.sha256(self.archive).hexdigest()
        self._stub("bazel", BAZEL)
        monkeypatch.setenv("PATH", f"{self.bin}{os.pathsep}{os.environ['PATH']}")
        monkeypatch.setenv("STUB_LOG", str(self.log))
        monkeypatch.setenv("STUB_CACHE", str(self.cache))
        monkeypatch.setenv("STUB_DEFS", str(self.defs))
        monkeypatch.setenv("STUB_FAILURE", str(self.failure))
        monkeypatch.setenv("STUB_NEEDS", "")
        monkeypatch.setenv("STUB_ID", "")
        monkeypatch.setenv("GIT_CONFIG_COUNT", "1")
        monkeypatch.setenv("GIT_CONFIG_KEY_0", f"url.file://{origin}.insteadOf")
        monkeypatch.setenv("GIT_CONFIG_VALUE_0", "https://github.com/example/demo.git")
        self.monkeypatch = monkeypatch

    def _stub(self, name: str, text: str) -> None:
        path = self.bin / name
        path.write_text(text, encoding="utf-8")
        path.chmod(path.stat().st_mode | stat.S_IXUSR)

    def refuse(
        self, name: str, definition: str, *, url: str = URL, integrity: str
    ) -> None:
        """The fetch fails on `name` until `self.digest` is cached, and
        `mod show_repo` of it prints `definition`."""
        self.failure.write_text(FAILURE.format(name=name, url=url), encoding="utf-8")
        (self.defs / f"@@{name}").write_text(
            definition.format(name=name, url=url, integrity=integrity, prefix=PREFIX),
            encoding="utf-8",
        )
        self.monkeypatch.setenv("STUB_NEEDS", self.digest)
        self.monkeypatch.setenv("STUB_ID", _id(url))

    def calls(self) -> list[str]:
        return self.log.read_text(encoding="utf-8").splitlines()

    def cached(self) -> list[Path]:
        return sorted(self.cache.rglob("file")) if self.cache.exists() else []


@pytest.fixture
def session(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> Session:
    return Session(tmp_path, monkeypatch)


def test_a_passing_fetch_does_nothing(
    session: Session, capsys: pytest.CaptureFixture[str]
) -> None:
    assert prefetch.main([]) == 0
    assert session.calls() == ["fetch --keep_going //..."]
    assert session.cached() == []
    assert capsys.readouterr().err == ""


def test_a_refused_archive_that_reproduces_is_cached(session: Session) -> None:
    session.refuse(MODULE_REPO, MODULE_DEFINITION, integrity=_sri(session.digest))
    assert prefetch.main([]) == 0
    [stored] = session.cached()
    assert (
        stored == session.cache / "content_addressable/sha256" / session.digest / "file"
    )
    assert stored.read_bytes() == session.archive
    # Bazel 9 takes a cached archive only beside the empty index file its
    # canonical id names, the URL for a definition that sets none.
    index = stored.parent / f"id-{_id(URL)}"
    assert sorted(stored.parent.iterdir()) == sorted([stored, index])
    assert index.read_bytes() == b""
    # The second fetch is the one that passes: it is made after the cache is written.
    assert session.calls() == [
        "fetch --keep_going //...",
        "info repository_cache",
        f"mod show_repo @@{MODULE_REPO}",
        "fetch --keep_going //...",
    ]


def test_an_extension_repository_is_rebuilt(session: Session) -> None:
    session.refuse(EXTENSION_REPO, EXTENSION_DEFINITION, integrity=_sri(session.digest))
    assert prefetch.main([]) == 0
    assert [path.read_bytes() for path in session.cached()] == [session.archive]
    assert f"mod show_repo @@{EXTENSION_REPO}" in session.calls()


def test_bazel_flags_reach_every_bazel_command(session: Session) -> None:
    session.refuse(MODULE_REPO, MODULE_DEFINITION, integrity=_sri(session.digest))
    assert prefetch.main(["--config=online"]) == 0
    assert session.calls() == [
        "fetch --keep_going --config=online //...",
        "info --config=online repository_cache",
        f"mod --config=online show_repo @@{MODULE_REPO}",
        "fetch --keep_going --config=online //...",
    ]


def test_a_mismatch_fails_and_caches_nothing(
    session: Session, capsys: pytest.CaptureFixture[str]
) -> None:
    recorded = hashlib.sha256(b"not the archive").hexdigest()
    session.refuse(MODULE_REPO, MODULE_DEFINITION, integrity=_sri(recorded))
    assert prefetch.main([]) != 0
    assert session.cached() == []
    error = capsys.readouterr().err
    for fact in (MODULE_REPO, URL, _sri(recorded), _sri(session.digest)):
        assert fact in error


def test_a_non_github_failure_is_named(
    session: Session, capsys: pytest.CaptureFixture[str]
) -> None:
    other = "https://downloads.example.com/demo-1.0.0.tar.gz"
    session.refuse(
        MODULE_REPO, MODULE_DEFINITION, url=other, integrity=_sri(session.digest)
    )
    session._stub("git", GIT_MUST_NOT_RUN)
    assert prefetch.main([]) != 0
    assert session.cached() == []
    assert not any(call.startswith("git ") for call in session.calls())
    error = capsys.readouterr().err
    assert MODULE_REPO in error
    assert "not a GitHub source archive" in error


def test_an_unparseable_failure_is_named(
    session: Session, capsys: pytest.CaptureFixture[str]
) -> None:
    session.failure.write_text(
        "ERROR: something Bazel has not printed before\n", encoding="utf-8"
    )
    session.monkeypatch.setenv("STUB_NEEDS", session.digest)
    assert prefetch.main([]) != 0
    assert session.cached() == []
    assert "not a GitHub archive failure" in capsys.readouterr().err


def test_a_repository_that_fails_after_it_was_cached_ends_the_run(
    session: Session, capsys: pytest.CaptureFixture[str]
) -> None:
    session.refuse(MODULE_REPO, MODULE_DEFINITION, integrity=_sri(session.digest))
    # The fetch needs a digest this tool never writes.
    session.monkeypatch.setenv("STUB_NEEDS", hashlib.sha256(b"other").hexdigest())
    assert prefetch.main([]) != 0
    assert "still fails" in capsys.readouterr().err


def test_the_failed_repositories_are_read_once_each_from_noisy_output() -> None:
    output = (
        FAILURE.format(name="google_benchmark+", url=URL)
        + FAILURE.format(name="google_benchmark+", url=URL)
        + FAILURE.format(name=EXTENSION_REPO, url=URL)
    )
    assert prefetch.failed_repositories(output) == ["google_benchmark+", EXTENSION_REPO]
    assert prefetch.failed_repositories("INFO: Build completed\n") == []


def test_a_definition_names_url_or_urls_prefix_and_integrity() -> None:
    integrity = _sri(hashlib.sha256(b"x").hexdigest())
    for shape in (MODULE_DEFINITION, EXTENSION_DEFINITION):
        text = shape.format(name="n", url=URL, integrity=integrity, prefix=PREFIX)
        definition = prefetch.parse_definition(text)
        assert definition.urls == (URL,)
        assert definition.strip_prefix == PREFIX
        assert definition.integrity == integrity
        assert prefetch.expected_sha256(definition) == hashlib.sha256(b"x").hexdigest()


def test_the_canonical_id_is_the_urls_joined_by_spaces() -> None:
    """Bazel's default for an http_archive that sets no canonical_id."""
    mirror = "https://mirror.example.com/demo-1.0.0.tar.gz"
    text = MODULE_DEFINITION.replace('"{url}"', f'"{{url}}", "{mirror}"').format(
        name="n", url=URL, integrity="", prefix=PREFIX
    )
    definition = prefetch.parse_definition(text)
    assert definition.urls == (URL, mirror)
    assert prefetch.canonical_id(definition) == f"{URL} {mirror}"


def test_a_canonical_id_the_definition_sets_is_kept() -> None:
    text = MODULE_DEFINITION.replace(
        "  strip_prefix", '  canonical_id = "demo-1.0.0",\n  strip_prefix'
    ).format(name="n", url=URL, integrity="", prefix=PREFIX)
    assert prefetch.canonical_id(prefetch.parse_definition(text)) == "demo-1.0.0"


@pytest.mark.parametrize(
    ("url", "expected"),
    [
        (
            "https://github.com/google/benchmark/archive/refs/tags/v1.9.5.tar.gz",
            ("https://github.com/google/benchmark.git", "refs/tags/v1.9.5"),
        ),
        (
            "https://github.com/o/r/archive/0123456789abcdef0123456789abcdef01234567.tar.gz",
            ("https://github.com/o/r.git", "0123456789abcdef0123456789abcdef01234567"),
        ),
        ("https://github.com/o/r/releases/download/v1/r.tar.gz", None),
        ("https://github.com/o/r/archive/refs/tags/v1.zip", None),
        ("https://example.com/o/r/archive/v1.tar.gz", None),
    ],
)
def test_only_a_github_tar_archive_is_recognized(
    url: str, expected: tuple[str, str] | None
) -> None:
    assert prefetch.github_archive(url) == expected


def test_the_make_target_keeps_a_multi_word_bazel_whole() -> None:
    # A BAZEL with startup options must reach --bazel as one value, or its
    # options land after the command, where Bazel rejects them.
    variables = {"BAZEL": "bazel --output_user_root=/x", "BAZEL_FLAGS": ""}
    if not (ROOT / "Makefile").exists():
        # The command .agents/project.toml maps the target to.
        recipe = [targets.command(ROOT, "prefetch-cpp", variables)[2]]
        words = shlex.split(recipe[0])
        assert words[words.index("--bazel") + 1] == "bazel --output_user_root=/x"
        return
    # A make this test runs under (make test-py, make check) passes its own
    # flags down; without them the dry run prints only the recipe.
    env = {
        key: value
        for key, value in os.environ.items()
        if key not in {"MAKEFLAGS", "MFLAGS", "MAKELEVEL", "MAKEOVERRIDES"}
    }
    result = subprocess.run(
        [
            "make",
            "-n",
            "-s",
            "--no-print-directory",
            "prefetch-cpp",
            *(f"{name}={value}" for name, value in variables.items()),
        ],
        capture_output=True,
        text=True,
        check=True,
        env=env,
    )
    recipe = [
        line for line in result.stdout.splitlines() if "tools.cpp.prefetch" in line
    ]
    assert len(recipe) == 1, result.stdout
    words = shlex.split(recipe[0])
    assert words[words.index("--bazel") + 1] == "bazel --output_user_root=/x"


@pytest.mark.parametrize(
    ("strip_prefix", "root"),
    [
        ("benchmark-1.9.5", "benchmark-1.9.5"),
        ("mcap-releases-cpp-v2.1.3/cpp/mcap", "mcap-releases-cpp-v2.1.3"),
        ("/lua-5.4.8/", "lua-5.4.8"),
    ],
)
def test_the_archive_root_is_the_first_directory_of_strip_prefix(
    strip_prefix: str, root: str
) -> None:
    assert prefetch.archive_root(strip_prefix) == root
