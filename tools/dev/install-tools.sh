#!/usr/bin/env bash
# Installs pinned tools from containers/packages/toolchain.env into a prefix.
#
# The one place the install mechanics live: the development image, a native
# host, CI and a Claude Code cloud session all call this script, so a version
# bump or a changed download URL is one edit, not four.
#
# Usage: tools/dev/install-tools.sh [--prefix DIR] [--check] [TOOL...]
#   TOOL     a tool the toolchain file pins; with none, every one of them
#   --prefix install under DIR/bin (default: /usr/local, or ~/.local without root)
#   --check  install nothing; exit 1 if a tool is missing or at another version
#
# Each tool is skipped when the pinned version is already on PATH, and every
# archive is verified against its SHA256 before it is unpacked.
set -euo pipefail

script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
root="$(cd -- "$(dirname -- "$script_source")/../.." && pwd)"

# shellcheck source-path=SCRIPTDIR/../..
# shellcheck source=containers/packages/toolchain.env
source "$root/containers/packages/toolchain.env"

usage() { sed -n '2,/^set -euo/{/^#/s/^# \{0,1\}//p}' "$0"; }

prefix=""
check=0
tools=()
while [[ $# -gt 0 ]]; do
  case "$1" in
    --prefix) prefix="$2"; shift 2 ;;
    --check) check=1; shift ;;
    -h | --help) usage; exit 0 ;;
    -*) echo "install-tools: unknown option $1" >&2; exit 2 ;;
    *) tools+=("$1"); shift ;;
  esac
done
# Every tool the toolchain file pins a download for, in the file's order:
# what a module adds to that file is installed without any caller naming it.
if [[ ${#tools[@]} -eq 0 ]]; then
  mapfile -t tools < <(grep -oP '^\K[A-Z]+(?=_SHA256_X86_64=)' "$root/containers/packages/toolchain.env" \
    | tr '[:upper:]' '[:lower:]')
fi
if [[ -z "$prefix" ]]; then
  if [[ "$(id -u)" -eq 0 ]]; then prefix=/usr/local; else prefix="$HOME/.local"; fi
fi

case "$(uname -m)" in
  x86_64 | amd64) arch=X86_64 ;;
  aarch64 | arm64) arch=AARCH64 ;;
  *) echo "install-tools: unsupported architecture $(uname -m)" >&2; exit 1 ;;
esac

installed_version() {
  case "$1" in
    uv) uv --version 2>/dev/null | awk '{print $2}' ;;
    node) node --version 2>/dev/null | sed 's/^v//' ;;
    # --version answers without starting a Bazel server.
    bazel) bazel --version 2>/dev/null | awk '{print $2}' ;;
    # A release prints its tag with a commit suffix, 8.5.1-3-g0951e28.
    buildifier) buildifier --version 2>/dev/null | awk '/^buildifier version:/{sub(/-.*/, "", $3); print $3}' ;;
    shellcheck) shellcheck --version 2>/dev/null | awk '/^version:/{print $2}' ;;
    actionlint) actionlint --version 2>/dev/null | head -1 ;;
  esac
}

pinned_version() {
  local var
  var="$(tr '[:lower:]' '[:upper:]' <<<"$1")_VERSION"
  printf '%s' "${!var:?no pin for $1 in toolchain.env}"
}

url_for() {
  local tool="$1" version="$2"
  case "$tool:$arch" in
    uv:X86_64) echo "https://github.com/astral-sh/uv/releases/download/${version}/uv-x86_64-unknown-linux-gnu.tar.gz" ;;
    uv:AARCH64) echo "https://github.com/astral-sh/uv/releases/download/${version}/uv-aarch64-unknown-linux-gnu.tar.gz" ;;
    node:X86_64) echo "https://nodejs.org/dist/v${version}/node-v${version}-linux-x64.tar.xz" ;;
    node:AARCH64) echo "https://nodejs.org/dist/v${version}/node-v${version}-linux-arm64.tar.xz" ;;
    bazel:X86_64) echo "https://github.com/bazelbuild/bazel/releases/download/${version}/bazel-${version}-linux-x86_64" ;;
    bazel:AARCH64) echo "https://github.com/bazelbuild/bazel/releases/download/${version}/bazel-${version}-linux-arm64" ;;
    buildifier:X86_64) echo "https://github.com/bazelbuild/buildtools/releases/download/v${version}/buildifier-linux-amd64" ;;
    buildifier:AARCH64) echo "https://github.com/bazelbuild/buildtools/releases/download/v${version}/buildifier-linux-arm64" ;;
    shellcheck:X86_64) echo "https://github.com/koalaman/shellcheck/releases/download/v${version}/shellcheck-v${version}.linux.x86_64.tar.xz" ;;
    shellcheck:AARCH64) echo "https://github.com/koalaman/shellcheck/releases/download/v${version}/shellcheck-v${version}.linux.aarch64.tar.xz" ;;
    actionlint:X86_64) echo "https://github.com/rhysd/actionlint/releases/download/v${version}/actionlint_${version}_linux_amd64.tar.gz" ;;
    actionlint:AARCH64) echo "https://github.com/rhysd/actionlint/releases/download/v${version}/actionlint_${version}_linux_arm64.tar.gz" ;;
    *) echo "install-tools: unknown tool $tool" >&2; return 1 ;;
  esac
}

install_one() {
  local tool="$1" version sha_var sha url tmp archive
  version="$(pinned_version "$tool")"
  sha_var="$(tr '[:lower:]' '[:upper:]' <<<"$tool")_SHA256_${arch}"
  sha="${!sha_var:?no checksum $sha_var in toolchain.env}"
  url="$(url_for "$tool" "$version")"

  tmp="$(mktemp -d)"
  # shellcheck disable=SC2064 # expand now: tmp is local to this call
  trap "rm -rf '$tmp'" RETURN
  archive="$tmp/${url##*/}"
  # Retries with backoff, because a flaky download fails a whole CI run.
  curl -fsSL --retry 4 --retry-connrefused -o "$archive" "$url"
  echo "$sha  $archive" | sha256sum --check --quiet

  mkdir -p "$prefix/bin"
  case "$tool" in
    uv)
      tar -xzf "$archive" -C "$tmp" --strip-components=1
      install -m 0755 "$tmp/uv" "$tmp/uvx" "$prefix/bin/"
      ;;
    node)
      mkdir -p "$prefix/lib/node"
      tar -xJf "$archive" -C "$prefix/lib/node" --strip-components=1
      ln -sf ../lib/node/bin/node "$prefix/bin/node"
      ln -sf ../lib/node/bin/npm "$prefix/bin/npm"
      ln -sf ../lib/node/bin/npx "$prefix/bin/npx"
      ;;
    # Both are single binaries, not archives.
    bazel)
      install -m 0755 "$archive" "$prefix/bin/bazel"
      ;;
    buildifier)
      install -m 0755 "$archive" "$prefix/bin/buildifier"
      ;;
    shellcheck)
      tar -xJf "$archive" -C "$tmp" --strip-components=1
      install -m 0755 "$tmp/shellcheck" "$prefix/bin/"
      ;;
    actionlint)
      tar -xzf "$archive" -C "$tmp" actionlint
      install -m 0755 "$tmp/actionlint" "$prefix/bin/"
      ;;
  esac
}

export PATH="$prefix/bin:$PATH"
failed=0
for tool in "${tools[@]}"; do
  want="$(pinned_version "$tool")"
  have="$(installed_version "$tool" || true)"
  if [[ "$have" == "$want" ]]; then
    echo "$tool $want: already installed"
  elif [[ "$check" -eq 1 ]]; then
    echo "$tool: want $want, found ${have:-nothing}" >&2
    failed=1
  else
    echo "$tool $want: installing into $prefix (found ${have:-nothing})"
    install_one "$tool"
  fi
done
exit "$failed"
