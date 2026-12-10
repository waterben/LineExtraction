"""Fill Bazel's repository cache with the GitHub source archives a network
refuses, so a cloud session can build the C++ stack.

A cloud session's proxy lets `git clone` of a GitHub repository through but
refuses the `https://github.com/<owner>/<repo>/archive/<ref>.tar.gz` download
a Bazel module or a module extension names, so `google_benchmark` and
pybind11 fail at the fetch. This tool:

1. runs `bazel fetch //...` and stops when it passes;
2. otherwise takes each repository the fetch failed on and reads its source
   archive's URL, `strip_prefix` and integrity from Bazel's own definition of
   it, `bazel mod show_repo`, which covers a registry module's archive and a
   module extension's alike;
3. clones the repository at the archive's ref and rebuilds the archive with
   `git archive --prefix=<top>/` compressed by `gzip -cn`, the bytes GitHub
   serves, where `<top>` is the first directory of `strip_prefix`: a
   definition may strip a folder inside the archive, as mcap's
   `mcap-releases-cpp-v2.1.3/cpp/mcap` does;
4. writes the rebuilt archive into the repository cache under its sha256,
   `<cache>/content_addressable/sha256/<hex>/file`, only when that equals
   the recorded integrity, beside the empty `id-<sha256 of its canonical id>`
   file without which Bazel 9 does not take a cached archive -- the
   canonical id being the definition's own, else its URLs joined by spaces,
   Bazel's default;
5. fetches again, until the fetch passes or a round makes no progress.

A failure the tool cannot rebuild -- a repository that is not a GitHub source
archive, a hash that does not reproduce, a failure whose repository the output
does not name -- is named, and the exit status is non-zero. Nothing outside the
repository cache is written, and no tracked file changes.

The parsers are pure, so the failure text and the definition's shape are
plain unit tests. The command line:

    python3 -m tools.cpp.prefetch [--bazel BAZEL] [BAZEL_FLAG ...]
"""

from __future__ import annotations

import argparse
import base64
import binascii
import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

# Each round caches what its fetch reported, and a repository that fails
# again after it was cached ends the run, so the bound is a backstop.
MAX_ROUNDS = 25

FAILED_REPOSITORY = re.compile(
    r"An error occurred during the fetch of repository '(?P<name>[^']+)'"
)
GITHUB_ARCHIVE = re.compile(
    r"^https://github\.com/(?P<owner>[A-Za-z0-9_.-]+)/(?P<repo>[A-Za-z0-9_.-]+)"
    r"/archive/(?P<ref>[A-Za-z0-9_./+-]+?)(?:\.tar\.gz|\.tgz)$"
)
COMMIT = re.compile(r"^[0-9a-f]{40}$")
URL_FIELD = re.compile(
    r"^\s*urls?\s*=\s*(?P<value>\[[^\]]*\]|\"[^\"]*\")", re.MULTILINE
)
QUOTED = re.compile(r"\"([^\"]*)\"")
INTEGRITY_FIELD = re.compile(r"^\s*integrity\s*=\s*\"(?P<value>[^\"]*)\"", re.MULTILINE)
SHA256_FIELD = re.compile(
    r"^\s*sha256\s*=\s*\"(?P<value>[0-9a-fA-F]{64})\"", re.MULTILINE
)
PREFIX_FIELD = re.compile(r"^\s*strip_prefix\s*=\s*\"(?P<value>[^\"]*)\"", re.MULTILINE)
CANONICAL_ID_FIELD = re.compile(
    r"^\s*canonical_id\s*=\s*\"(?P<value>[^\"]*)\"", re.MULTILINE
)


class PrefetchError(Exception):
    """A repository that cannot be rebuilt into the cache, with the reason."""


@dataclass(frozen=True)
class Definition:
    """The source archive Bazel's definition of a repository names."""

    urls: tuple[str, ...]
    strip_prefix: str
    sha256: str | None
    integrity: str | None
    canonical_id: str = ""


def failed_repositories(output: str) -> list[str]:
    """The repositories a failed fetch names, in order and without repeats.

    Bazel prints `An error occurred during the fetch of repository '<name>'`
    for each repository whose fetch raised, `<name>` being the canonical name
    such as `google_benchmark+` or `pybind11_bazel++internal_configure_extension+pybind11`.
    Output that has no such line yields nothing."""
    seen: dict[str, None] = {}
    for match in FAILED_REPOSITORY.finditer(output):
        seen.setdefault(match.group("name"), None)
    return list(seen)


def parse_definition(output: str) -> Definition:
    """`bazel mod show_repo`'s url or urls, strip_prefix, integrity and
    canonical_id."""
    urls: list[str] = []
    match = URL_FIELD.search(output)
    if match:
        urls = QUOTED.findall(match.group("value"))
    integrity = INTEGRITY_FIELD.search(output)
    sha256 = SHA256_FIELD.search(output)
    prefix = PREFIX_FIELD.search(output)
    canonical = CANONICAL_ID_FIELD.search(output)
    return Definition(
        urls=tuple(urls),
        strip_prefix=prefix.group("value") if prefix else "",
        sha256=sha256.group("value").lower() if sha256 else None,
        integrity=integrity.group("value") if integrity else None,
        canonical_id=canonical.group("value") if canonical else "",
    )


def canonical_id(definition: Definition) -> str:
    """The canonical id Bazel files a definition's download under: the one it
    sets, else its URLs joined by spaces, http_archive's default."""
    return definition.canonical_id or " ".join(definition.urls)


def github_archive(url: str) -> tuple[str, str] | None:
    """The clone URL and the ref of a GitHub source archive, or None."""
    match = GITHUB_ARCHIVE.match(url)
    if not match:
        return None
    return (
        f"https://github.com/{match.group('owner')}/{match.group('repo')}.git",
        match.group("ref"),
    )


def expected_sha256(definition: Definition) -> str:
    """The sha256, in hex, a definition's integrity or sha256 records."""
    if definition.sha256:
        return definition.sha256
    integrity = definition.integrity or ""
    if integrity.startswith("sha256-"):
        try:
            return base64.b64decode(integrity[len("sha256-") :], validate=True).hex()
        except binascii.Error:
            pass
    raise PrefetchError(
        "its definition records no sha256 integrity "
        f"(integrity {integrity!r}), so a rebuilt archive cannot be checked"
    )


def sri(hex_digest: str) -> str:
    """A sha256 in hex as Bazel's `sha256-<base64>` integrity."""
    return "sha256-" + base64.b64encode(bytes.fromhex(hex_digest)).decode("ascii")


def _git(command: Sequence[str]) -> subprocess.CompletedProcess[bytes]:
    """Run git without a credential prompt, raising on a failure."""
    return subprocess.run(
        command,
        capture_output=True,
        env={**os.environ, "GIT_TERMINAL_PROMPT": "0"},
        check=True,
    )


def archive_root(strip_prefix: str) -> str:
    """The top directory of a GitHub source archive: the first component of
    the `strip_prefix` a definition names, which may reach further into it."""
    return strip_prefix.strip("/").split("/", 1)[0]


def rebuild_archive(
    clone_url: str, ref: str, strip_prefix: str, scratch: Path
) -> bytes:
    """GitHub's `.tar.gz` of `ref`, rebuilt from a depth-1 clone.

    `gzip -cn` is what GitHub's bytes need: git's built-in gzip yields the
    same tar stream under a different header."""
    clone = scratch / "clone"
    try:
        if COMMIT.match(ref):
            _git(["git", "init", "--quiet", str(clone)])
            _git(
                [
                    "git",
                    "-C",
                    str(clone),
                    "fetch",
                    "--quiet",
                    "--depth",
                    "1",
                    clone_url,
                    ref,
                ]
            )
            tree = "FETCH_HEAD"
        else:
            branch = re.sub(r"^refs/(?:tags|heads)/", "", ref)
            _git(
                [
                    "git", "clone", "--quiet", "--depth", "1", "--branch", branch,
                    clone_url, str(clone),
                ]
            )  # fmt: skip
            tree = "HEAD"
        archived = _git(
            [
                "git", "-C", str(clone), "-c", "tar.tar.gz.command=gzip -cn",
                "archive", "--format=tar.gz", f"--prefix={strip_prefix}/", tree,
            ]
        )  # fmt: skip
    except subprocess.CalledProcessError as error:
        detail = error.stderr.decode("utf-8", "replace").strip() if error.stderr else ""
        raise PrefetchError(
            f"git failed to clone and archive {clone_url} at {ref}: {detail}"
        ) from error
    return archived.stdout


def store(cache: Path, digest: str, archive: bytes, canonical: str) -> Path:
    """Write `archive` into the repository cache under its sha256, with the
    empty index file that names its canonical id: Bazel 9 looks an archive
    up by both, and downloads again when the index file is missing."""
    directory = cache / "content_addressable" / "sha256" / digest
    directory.mkdir(parents=True, exist_ok=True)
    target = directory / "file"
    handle, temporary = tempfile.mkstemp(dir=directory, prefix=".file-")
    try:
        with os.fdopen(handle, "wb") as out:
            out.write(archive)
        os.replace(temporary, target)
    except BaseException:
        Path(temporary).unlink(missing_ok=True)
        raise
    if canonical:
        name = hashlib.sha256(canonical.encode("utf-8")).hexdigest()
        (directory / f"id-{name}").touch()
    return target


def prefetch_repository(
    name: str, bazel: Sequence[str], flags: Sequence[str], cache: Path
) -> None:
    """Rebuild one repository's source archive into the cache."""
    shown = subprocess.run(
        [*bazel, "mod", *flags, "show_repo", f"@@{name}"],
        capture_output=True,
        text=True,
        check=False,
    )
    if shown.returncode != 0:
        raise PrefetchError(
            f"@@{name}: Bazel has no definition of it to read "
            f"(mod show_repo exited {shown.returncode}), so it is not a source archive "
            "this tool can rebuild"
        )
    definition = parse_definition(shown.stdout)
    for url in definition.urls:
        found = github_archive(url)
        if found:
            break
    else:
        listed = ", ".join(definition.urls) or "no URL"
        raise PrefetchError(
            f"@@{name}: its source is not a GitHub source archive ({listed}), "
            "so it cannot be rebuilt from a clone"
        )
    clone_url, ref = found
    try:
        want = expected_sha256(definition)
        if not definition.strip_prefix:
            raise PrefetchError(
                "its definition has no strip_prefix to rebuild the archive under"
            )
        with tempfile.TemporaryDirectory(prefix="prefetch-cpp-") as scratch:
            archive = rebuild_archive(
                clone_url, ref, archive_root(definition.strip_prefix), Path(scratch)
            )
    except PrefetchError as error:
        raise PrefetchError(f"@@{name} ({url}): {error}") from error
    got = hashlib.sha256(archive).hexdigest()
    if got != want:
        raise PrefetchError(
            f"@@{name} ({url}): the archive rebuilt from {clone_url} at {ref} does not "
            f"reproduce its recorded hash; expected {sri(want)}, rebuilt {sri(got)}"
        )
    store(cache, got, archive, canonical_id(definition))
    print(f"prefetch-cpp: cached @@{name} ({url}) as sha256 {got}")


def prefetch(bazel: Sequence[str], flags: Sequence[str]) -> int:
    """Run the fetch rounds; the exit status."""
    command = [*bazel, "fetch", "--keep_going", *flags, "//..."]
    cached: set[str] = set()
    cache: Path | None = None
    for _ in range(MAX_ROUNDS):
        fetched = subprocess.run(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            check=False,
        )
        if fetched.returncode == 0:
            return 0
        names = failed_repositories(fetched.stdout)
        if not names:
            print(
                "prefetch-cpp: the fetch failed, but no repository's fetch error is in its "
                "output, so this is not a GitHub archive failure to rebuild:\n"
                + fetched.stdout[-2000:],
                file=sys.stderr,
            )
            return 1
        again = [name for name in names if name in cached]
        if again:
            print(
                "prefetch-cpp: the fetch still fails after its archive was cached for "
                + ", ".join(f"@@{name}" for name in again),
                file=sys.stderr,
            )
            return 1
        if cache is None:
            where = subprocess.run(
                [*bazel, "info", *flags, "repository_cache"],
                capture_output=True,
                text=True,
                check=False,
            )
            if where.returncode != 0 or not where.stdout.strip():
                print(
                    "prefetch-cpp: bazel info repository_cache failed", file=sys.stderr
                )
                return 1
            cache = Path(where.stdout.strip().splitlines()[-1])
        failures = 0
        for name in names:
            try:
                prefetch_repository(name, bazel, flags, cache)
                cached.add(name)
            except PrefetchError as error:
                print(f"prefetch-cpp: {error}", file=sys.stderr)
                failures += 1
        if failures:
            return 1
    print("prefetch-cpp: the fetch still fails after the last round", file=sys.stderr)
    return 1


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument(
        "--bazel", default="bazel", help="the Bazel command (default: bazel)"
    )
    # Every other argument is a flag for each Bazel command, as BAZEL_FLAGS is.
    args, flags = parser.parse_known_args(argv)
    if shutil.which("git") is None:
        print("prefetch-cpp: git is required", file=sys.stderr)
        return 1
    return prefetch(args.bazel.split(), flags)


if __name__ == "__main__":
    sys.exit(main())
