#!/usr/bin/env bash
# Reports what is actually installed against the versions this repository pins.
#
# tools/quality/lint_contract_test.sh asserts that the *declared* pins agree with
# each other. Nothing else checks what is on PATH, so a host running another
# Node or uv passes every gate without comment until something behaves
# differently here than in CI.
#
# Deliberately not part of `make check`: a version mismatch is worth knowing
# about, and is not by itself a reason to fail a run that otherwise passes.
set -euo pipefail

script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
root="$(cd -- "$(dirname -- "$script_source")/../.." && pwd)"

# shellcheck source-path=SCRIPTDIR/../..
# shellcheck source=containers/packages/toolchain.env
source "$root/containers/packages/toolchain.env"

mismatches=0
missing=0
broken=0

row() { printf '  %-12s %-10s %-24s %s\n' "$1" "$2" "$3" "$4"; }

report() {
  local tool="$1" expected="$2" found="$3"
  if [[ -z "$found" ]]; then
    row "$tool" "$expected" "(not installed)" "MISSING"
    missing=$((missing + 1))
  elif [[ "$found" == "$expected"* ]]; then
    row "$tool" "$expected" "$found" "ok"
  else
    row "$tool" "$expected" "$found" "MISMATCH"
    mismatches=$((mismatches + 1))
  fi
}

# A tool that is on PATH and whose version command exits non-zero, or prints
# nothing the filter can read, is installed but unusable: corepack's pnpm shim
# does this when it cannot write its cache. Naming the path it resolved to
# tells the person which binary to replace, which "not installed" would hide.
report_broken() {
  row "$1" "$2" "$3" "BROKEN"
  broken=$((broken + 1))
}

first_line() { head -1; }
second_field() { awk '{print $2}'; }
without_v() { sed 's/^v//'; }
buildifier_version() { awk '/^buildifier version:/{print $3}'; }
shellcheck_version() { awk '/^version:/{print $2}'; }

# probe TOOL PINNED FILTER ARG...: run TOOL with ARG..., pipe its output
# through the FILTER function, and report the version that comes out.
probe() {
  local tool="$1" expected="$2" filter="$3" path raw found
  shift 3
  if ! path="$(command -v "$tool" 2>/dev/null)"; then
    report "$tool" "$expected" ""
    return 0
  fi
  if ! raw="$("$tool" "$@" 2>/dev/null)"; then
    report_broken "$tool" "$expected" "$path"
    return 0
  fi
  found="$(printf '%s\n' "$raw" | "$filter")"
  if [[ -z "$found" ]]; then
    report_broken "$tool" "$expected" "$path"
    return 0
  fi
  report "$tool" "$expected" "$found"
}

row "TOOL" "PINNED" "INSTALLED" "STATE"
probe uv "$UV_VERSION" second_field --version
# Python is the project environment's, not a tool on PATH: a failure to run it
# means there is no environment yet, which is missing rather than broken.
project_python() { (cd "$root" && uv run --no-sync python --version 2>/dev/null) || true; }
report python "$PYTHON_VERSION" "$(project_python | awk '{print $2}')"
probe node "$NODE_VERSION" without_v --version
probe bazel "$BAZEL_VERSION" second_field --version
probe buildifier "$BUILDIFIER_VERSION" buildifier_version --version
probe shellcheck "$SHELLCHECK_VERSION" shellcheck_version --version
probe actionlint "$ACTIONLINT_VERSION" first_line --version

# The system packages of containers/packages/ubuntu-cpp.txt, which the
# development image, bootstrap.sh, a cloud session's setup and CI all install:
# a machine without one fails a C++ target only when it runs, naming a binary
# rather than the package. Checked as online-session-setup.sh checks them,
# where dpkg-query exists, and skipped, saying so, elsewhere.
echo
if command -v dpkg-query >/dev/null 2>&1; then
  printf '  %-26s %s\n' "PACKAGE" "STATE"
  while IFS= read -r package; do
    # shellcheck disable=SC2016 # dpkg-query's own ${field} syntax, not the shell's
    if [[ "$(dpkg-query -W -f='${db:Status-Status}' "$package" 2>/dev/null)" == "installed" ]]; then
      printf '  %-26s %s\n' "$package" "ok"
    else
      printf '  %-26s %s\n' "$package" "MISSING"
      missing=$((missing + 1))
    fi
  done < <(grep -vE '^[[:space:]]*(#|$)' "$root/containers/packages/ubuntu-cpp.txt")
else
  echo "dpkg-query is not on PATH: skipped the check of containers/packages/ubuntu-cpp.txt"
fi

echo
if [[ "$missing" -gt 0 || "$mismatches" -gt 0 || "$broken" -gt 0 ]]; then
  echo "$mismatches mismatch(es), $missing missing, $broken broken. Run tools/dev/bootstrap.sh to install the pinned versions," >&2
  echo "or use the development container, which has them by construction." >&2
  exit 1
fi
echo "every tool matches containers/packages/toolchain.env"
