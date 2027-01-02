#!/usr/bin/env bash
# Holds the lint configuration to itself.
#
# Every tool in this repository is configured in more than one place: a path is
# excluded in .ruff.toml AND .pre-commit-config.yaml AND the spell check's
# command; a column width is set in .ruff.toml AND .editorconfig; a shell script
# must appear in tools/quality/shell-scripts.txt to be checked at all. Each of those
# pairs drifts silently -- the tool keeps passing while it stops looking at
# something. This test is what makes the drift loud.
#
# It runs against the real checkout, not a sandbox copy, because it reads
# several root-level configs together.
set -euo pipefail

script_source="$(readlink -f -- "${BASH_SOURCE[0]}")"
root="$(cd -- "$(dirname -- "$script_source")/../.." && pwd)"
cd "$root"

failures=0
fail() {
  echo "FAIL: $1" >&2
  failures=$((failures + 1))
}

# Whether the first argument equals one of the rest. A check never pipes into
# grep -q: it exits at its first match and leaves a writer still writing to die
# of SIGPIPE, which pipefail reports as a failed pipeline (check 8b).
contains() {
  local needle="$1" item
  shift
  for item in "$@"; do
    [[ "$item" == "$needle" ]] && return 0
  done
  return 1
}

# Where each make target's command is written: the Makefile, or in a
# repository that keeps none, .agents/project.toml's [commands.make] table,
# with .github/ci.toml's [gate.steps] listing the gate's targets
# (docs/development/ci.md#a-repository-without-a-makefile).
if [[ -f Makefile ]]; then
  commands_file=Makefile
else
  commands_file=.agents/project.toml
fi
# The command one target runs: its Makefile recipe, or its mapping.
recipe() {
  if [[ -f Makefile ]]; then
    awk -v target="$1" 'index($0, target ":") == 1 {f=1; next} f && /^\t/ {print; next} f {exit}' Makefile
  else
    python3 -c 'import sys, tomllib
with open(sys.argv[1], "rb") as f:
    print(tomllib.load(f).get("commands", {}).get("make", {}).get(sys.argv[2], ""))' \
      "$commands_file" "$1"
  fi
}
# Whether a target exists here.
has_target() {
  if [[ -f Makefile ]]; then
    grep -qE "^$1:" Makefile
  else
    [[ -n "$(recipe "$1")" ]]
  fi
}

# --- 1: the exclusion list is single-sourced ------------------------------
# format-exclusions.txt is the source of truth. Every path in it must be
# mirrored into ruff, pre-commit and the spell check's skip list,
# because each of those has its own syntax and none reads the file.
exclusions_file="tools/quality/format-exclusions.txt"
[[ -f "$exclusions_file" ]] || fail "$exclusions_file is missing"

mapfile -t exclusions < <(grep -vE '^\s*(#|$)' "$exclusions_file")
[[ ${#exclusions[@]} -gt 0 ]] || fail "$exclusions_file lists no paths"

for path in "${exclusions[@]}"; do
  # ruff: a bare path in extend-exclude.
  grep -Fq -- "\"$path\"" .ruff.toml \
    || fail ".ruff.toml extend-exclude does not list $path"

  # pre-commit: a regex branch, so the trailing slash becomes /.*  The final
  # branch of the alternation carries no trailing "|", so match the branch
  # itself rather than its delimiter.
  branch="${path%/}"
  grep -Fq -- "${branch}/.*" .pre-commit-config.yaml \
    || fail ".pre-commit-config.yaml exclude does not cover $path"

  # lint-spell: codespell's --skip takes ./-prefixed paths.
  grep -Fq -- "./${branch}" "$commands_file" \
    || fail "$commands_file lint-spell --skip does not cover $path"
done

# --- 2: column width is single-sourced ------------------------------------
ruff_width="$(grep -oP '^line-length\s*=\s*\K\d+' .ruff.toml || true)"
editor_py_width="$(awk '/^\[\*\.py\]/{f=1;next} /^\[/{f=0} f && /max_line_length/{print $3}' .editorconfig)"
[[ -n "$ruff_width" ]] || fail ".ruff.toml has no line-length"
[[ -n "$editor_py_width" ]] || fail ".editorconfig has no max_line_length for *.py"
if [[ "$ruff_width" != "$editor_py_width" ]]; then
  fail ".ruff.toml line-length ($ruff_width) != .editorconfig *.py max_line_length ($editor_py_width)"
fi

# --- 3: the Python import roots are single-sourced ------------------------
# isort has to be told which top-level names are first-party or it files one of
# this repository's own packages as third-party, which splits two first-party
# imports into two blocks -- and `make lint-py` then enforces that wrong
# grouping. The roots are the same ones pytest is given as `pythonpath`, so a
# package added to one and not the other is the failure this notices.
# `grep -oP '"\K[^"]+'` would alternate onto the ", " separators between
# entries, so the tokens are matched with their own quotes and then stripped.
# Either list may span several lines, so each is read up to its closing
# bracket; the comment lines inside carry no quotes and drop out.
toml_list() { awk -v key="$1" '$0 ~ "^"key {f=1} f {print} f && /\]/ {exit}' "$2"; }
ruff_roots="$(toml_list known-first-party .ruff.toml \
  | grep -oP '"[^"]+"' | tr -d '"' | sort | tr '\n' ' ')"
pytest_paths="$(toml_list pythonpath pyproject.toml \
  | grep -oP '"[^"]+"' | tr -d '"' | tr '\n' ' ')"
[[ -n "$ruff_roots" ]] || fail ".ruff.toml has no [lint.isort] known-first-party"
[[ -n "$pytest_paths" ]] || fail "pyproject.toml has no pythonpath"
# Every top-level importable package under a pythonpath root must be declared.
expected_roots=""
for base in $pytest_paths; do
  for candidate in "$base"/*/; do
    [[ -f "${candidate}__init__.py" ]] || continue
    expected_roots+="$(basename "$candidate") "
  done
done
# The bindings' extensions are imported by name beside those packages, so
# they are first-party too: every name a project_pybind_module call defines.
while read -r extension; do
  expected_roots+="$extension "
done < <(git ls-files -z '*BUILD.bazel' | xargs -0 -r grep -h -A2 'project_pybind_module(' |
  sed -n 's/^ *name = "\([^"]*\)".*/\1/p')
expected_roots="$(printf '%s' "$expected_roots" | tr ' ' '\n' | sort -u | tr '\n' ' ')"
if [[ "$ruff_roots" != "$expected_roots" ]]; then
  fail ".ruff.toml known-first-party ($ruff_roots) != the importable packages under pyproject.toml's pythonpath ($expected_roots)"
fi

# --- 4: every tracked shell script is actually checked --------------------
# The shellcheck list, tools/quality/shell-scripts.txt, is explicit on
# purpose: a glob would silently start checking a vendored script. The cost of
# being explicit is that a new script is invisible until it is listed, so this
# is the test that notices.
shell_list="tools/quality/shell-scripts.txt"
mapfile -t listed_sh < <(grep -vE '^[[:space:]]*(#|$)' "$shell_list")
mapfile -t tracked_sh < <(git ls-files '*.sh')
for script in "${tracked_sh[@]}"; do
  contains "$script" "${listed_sh[@]}" \
    || fail "$script is tracked but absent from the shellcheck list, $shell_list"
done
for script in "${listed_sh[@]}"; do
  [[ -f "$script" ]] || fail "$shell_list lists $script, which does not exist"
done
grep -qF -- "$shell_list" <<<"$(recipe lint-shell)$(grep -F 'SHELL_SCRIPTS :=' "$commands_file" || true)" \
  || fail "lint-shell in $commands_file does not read $shell_list"

# --- 4b: every tracked shell script is executable and has a shebang -------
for script in "${tracked_sh[@]}"; do
  [[ -x "$script" ]] || fail "$script is not executable"
  grep -qE '^#!' <<<"$(head -1 "$script")" || fail "$script has no shebang"
done

# --- 5: the codespell flags match between the two callers ----------------
# codespell runs from lint-spell and from pre-commit. Different flags mean a
# commit passes the hook and fails CI, or the reverse.
for flag in '--ignore-words=.codespellignore' '--uri-ignore-words-list' '--ignore-regex'; do
  grep -Fq -- "$flag" "$commands_file" \
    || fail "$commands_file lint-spell is missing codespell $flag"
  grep -Fq -- "$flag" .pre-commit-config.yaml \
    || fail ".pre-commit-config.yaml codespell hook is missing $flag"
done

# --- 6: the generated tree is not hand-edited ----------------------------
# .claude/ is generated from .agents/skills. A file there that is not a
# pointer adapter means someone edited the output instead of the input.
if [[ -d .claude/skills ]]; then
  while IFS= read -r -d '' skill; do
    name="$(basename "$(dirname "$skill")")"
    grep -q '^@\.\./\.\./\.\./\.agents/skills/' "$skill" \
      || fail ".claude/skills/$name/SKILL.md is not a pointer adapter -- edit .agents/skills/$name instead"
  done < <(find .claude/skills -name SKILL.md -print0)
fi

# --- 7: the toolchain is single-sourced ----------------------------------
# containers/packages/toolchain.env is the one place a tool version or
# checksum is written. Four installers read it -- the development image, a
# native host, CI and a cloud session -- and all four go through
# tools/dev/install-tools.sh, so the install mechanics are written once too.
# A copy anywhere else drifts silently: the image keeps building, with a
# different toolchain than CI.
toolchain="containers/packages/toolchain.env"
installer="tools/dev/install-tools.sh"
setup_action=".github/actions/setup/action.yml"
dockerfile="containers/dev.Dockerfile"
if [[ -f "$toolchain" ]]; then
  # shellcheck source-path=SCRIPTDIR/../..
  # shellcheck source=containers/packages/toolchain.env
  source "$toolchain"

  # Every tool the installer knows has a version and a checksum per
  # architecture; a missing checksum would make the installer fail on the
  # one machine nobody tested.
  mapfile -t installed_tools < <(grep -oP '^\s+\K[a-z]+(?=\)$)' "$installer")
  [[ ${#installed_tools[@]} -gt 0 ]] || fail "$installer names no tools"
  for tool in "${installed_tools[@]}"; do
    upper="${tool^^}"
    for var in "${upper}_VERSION" "${upper}_SHA256_X86_64" "${upper}_SHA256_AARCH64"; do
      [[ -n "${!var:-}" ]] || fail "$toolchain has no $var for the $tool that $installer installs"
    done
  done

  # Each installer calls the shared one rather than carrying its own.
  for caller in "$dockerfile" tools/dev/bootstrap.sh tools/dev/online-session-setup.sh "$setup_action"; do
    [[ -f "$caller" ]] || { fail "$caller is missing"; continue; }
    grep -Fq -- "install-tools.sh" "$caller" \
      || fail "$caller does not install through $installer"
  done

  # .python-version and .nvmrc are what uv, editors and nvm read.
  python_version="$(tr -d '[:space:]' < .python-version)"
  [[ "$python_version" == "$PYTHON_VERSION" ]] \
    || fail ".python-version is $python_version but $toolchain says PYTHON_VERSION=$PYTHON_VERSION"
  grep -Fq -- "requires-python = \">=$PYTHON_VERSION\"" pyproject.toml \
    || fail "pyproject.toml's requires-python does not start at PYTHON_VERSION=$PYTHON_VERSION"
  nvmrc="$(tr -d '[:space:]' < .nvmrc)"
  [[ "$nvmrc" == "${NODE_VERSION%%.*}" ]] \
    || fail ".nvmrc is $nvmrc but $toolchain says NODE_VERSION=$NODE_VERSION"

  # Every workflow that provisions does so through the setup action.
  grep -Fq -- "uses: ./.github/actions/setup" .github/workflows/ci.yml \
    || fail ".github/workflows/ci.yml does not provision through $setup_action"

  # No version literal in the files that install -- an env override, an
  # input, a download path: each is a copy of a pin. `uses:` lines are
  # excluded, since an action's own tag is not one, and so are comments and
  # the Dockerfile's FROM and a job's runs-on, which name a base image
  # rather than a tool.
  while IFS=: read -r file line text; do
    fail "$file:$line carries the version literal '$text'; read it from $toolchain"
  done < <(
    for f in "$setup_action" "$dockerfile" .github/workflows/*.yml; do
      [[ -f "$f" ]] || continue
      grep -nvE '^[[:space:]]*(-[[:space:]]+)?uses:|^[[:space:]]*#|^FROM |^[[:space:]]*runs-on:' "$f" \
        | awk -v f="$f" '{
            n = $0; sub(/:.*/, "", n); rest = substr($0, length(n) + 2)
            while (match(rest, /[0-9]+\.[0-9]+(\.[0-9]+)?/)) {
              print f ":" n ":" substr(rest, RSTART, RLENGTH)
              rest = substr(rest, RSTART + RLENGTH)
            }
          }'
    done
  )
else
  fail "$toolchain is missing"
fi

# The system packages a native host gets are a subset of the image's: a
# package added to bootstrap.sh alone is one the dev container lacks, which
# is how a host passes the gate and the dev container fails it. A word that
# expands a variable installs a package list, held to its readers below.
apt_packages() {
  sed -e ':a' -e '/\\$/{N;s/\\\n//;ba}' "$1" \
    | grep -oE 'apt-get install --yes --no-install-recommends[^&]*' \
    | sed -e 's/apt-get install --yes --no-install-recommends//' \
    | tr -s ' \t' '\n' | grep -vE '^$|^["$]' | sort -u
}
mapfile -t host_packages < <(apt_packages tools/dev/bootstrap.sh)
mapfile -t image_packages < <(apt_packages "$dockerfile")
[[ ${#host_packages[@]} -gt 0 ]] || fail "tools/dev/bootstrap.sh installs no apt packages this test can read"
for package in "${host_packages[@]}"; do
  contains "$package" "${image_packages[@]}" \
    || fail "tools/dev/bootstrap.sh installs $package, which $dockerfile does not"
done

# Every file the image copies is admitted by .dockerignore, which excludes
# everything else: a COPY of an excluded file fails only when the image builds.
while read -r source; do
  grep -qxF -- "!$source" .dockerignore \
    || fail "$dockerfile copies $source, which .dockerignore excludes"
done < <(awk '$1 == "COPY" && $2 !~ /^--/ {print $2}' "$dockerfile")

# A slow job runs whenever anything it is built from changes: its table in
# .github/ci.toml lists every path it depends on, the two files that define
# the job included, and names its targets. A repository without the table would
# never run the job: plan prints no job_<name> for a job its table lacks, so
# the job is skipped in every run, a full one included. The table is read with
# tomllib, as tools/ci/scope.py reads it: the reader prints a "table" line and
# a "<key> <value>" line per path and target, or why the file cannot be read.
ci_config=".github/ci.toml"
# check_job <job> <targets> <what the job runs> <path>...: fails for the job's
# table when it is missing, or lacks a path or a target (a space-separated list).
check_job() {
  local job="$1" targets="$2" what="$3" table path target
  shift 3
  table="$(python3 - "$ci_config" "$job" <<'EOF' || true
import sys
import tomllib

try:
    with open(sys.argv[1], "rb") as handle:
        jobs = tomllib.load(handle).get("jobs", {})
except (OSError, tomllib.TOMLDecodeError) as error:
    print(f"unreadable {error}")
    sys.exit(0)
job = jobs.get(sys.argv[2]) if isinstance(jobs, dict) else None
if isinstance(job, dict):
    print("table")
    for key in ("paths", "targets"):
        values = job.get(key)
        for value in values if isinstance(values, list) else []:
            print(key, value)
EOF
)"
  if [[ "$table" == unreadable* ]]; then
    fail "$ci_config cannot be read as TOML: ${table#unreadable }"
  elif grep -qxF -- "table" <<< "$table"; then
    for path in "$@"; do
      grep -qxF -- "paths $path" <<< "$table" \
        || fail "$ci_config's [jobs.$job] does not list $path among its paths: a change to it would not run $what"
    done
    for target in $targets; do
      grep -qxF -- "targets $target" <<< "$table" \
        || fail "$ci_config's [jobs.$job] does not name $target among its targets: the $job job would not run $what"
    done
  else
    fail "$ci_config has no [jobs.$job]: the $job job would never run"
  fi
}
# The dev image's inputs are everything containers/dev.Dockerfile is built
# from: the file itself, the package lists and pins it copies, the scripts
# under tools/dev/ it installs and runs, the dev container's definition and the
# ignore file that admits its context.
check_job dev-image "dev-image-check" "the dev image check" \
  containers/dev.Dockerfile "containers/packages/**" "tools/dev/*" \
  ".devcontainer/**" .dockerignore .github/workflows/ci.yml "$ci_config"
# And nothing else under containers/: the production images are not among its
# inputs, so a change to them alone must not build the dev image and run the
# whole gate inside it.
dev_image_paths="$(python3 - "$ci_config" <<'EOF' || true
import sys
import tomllib

try:
    with open(sys.argv[1], "rb") as handle:
        jobs = tomllib.load(handle).get("jobs", {})
except (OSError, tomllib.TOMLDecodeError):
    sys.exit(0)
job = jobs.get("dev-image") if isinstance(jobs, dict) else None
paths = job.get("paths") if isinstance(job, dict) else None
for value in paths if isinstance(paths, list) else []:
    print(value)
EOF
)"
for pattern in "containers/**" "containers/*"; do
  if grep -qxF -- "$pattern" <<< "$dev_image_paths"; then
    fail "$ci_config's [jobs.dev-image] lists $pattern: a change to the production images alone would build the dev image; list containers/dev.Dockerfile and containers/packages/** instead"
  fi
done
# Nor tools/dev/tests/: the tests never reach the image, and the gate already
# runs them, so a change to a test alone must not build it.
for pattern in "tools/dev/**" "tools/dev/tests/**"; do
  if grep -qxF -- "$pattern" <<< "$dev_image_paths"; then
    fail "$ci_config's [jobs.dev-image] lists $pattern: a change to tools/dev/tests/ alone would build the dev image; list tools/dev/* instead"
  fi
done
# The dev image check runs the image as the caller's uid, not root, so a tool
# installed under /root -- an installer's default ~/.local/bin while the build
# runs as root -- is out of that user's reach. Every tool goes under
# /usr/local, through tools/dev/install-tools.sh.
dev_dockerfile_code="$(grep -vE '^[[:space:]]*#' "$dockerfile" || true)"
if grep -qE '(^|[^[:alnum:]_])/root([/[:space:]:"]|$)' <<< "$dev_dockerfile_code"; then
  fail "$dockerfile names /root: the dev image check runs the image as a non-root uid, which cannot read it; install into /usr/local instead"
fi

# The secret scan runs gitleaks from a container image, never from the host
# or through gitleaks-action, which an organization-owned repository can run
# only with a license key. The toolchain pins that image by version and
# digest, once, as GITLEAKS_IMAGE, and no other tracked file names a gitleaks
# image with a tag or a digest.
gitleaks_pin_re='^ghcr\.io/gitleaks/gitleaks:v[0-9]+\.[0-9]+\.[0-9]+@sha256:[0-9a-f]{64}$'
mapfile -t gitleaks_pins < <(sed -n 's/^GITLEAKS_IMAGE=//p' "$toolchain")
if [[ ${#gitleaks_pins[@]} -ne 1 ]]; then
  fail "$toolchain defines GITLEAKS_IMAGE ${#gitleaks_pins[@]} times, not once"
elif [[ ! "${gitleaks_pins[0]}" =~ $gitleaks_pin_re ]]; then
  fail "$toolchain's GITLEAKS_IMAGE is not ghcr.io/gitleaks/gitleaks:v<version>@sha256:<64 hex>"
fi
while IFS=: read -r file line _; do
  fail "$file:$line names a gitleaks image; read GITLEAKS_IMAGE from $toolchain"
done < <(git grep -nE 'gitleaks/gitleaks[:@]' -- . ":!$toolchain" ':!openspec/changes' ':!tools/quality/lint_contract_test.sh' || true)

# Every label a release-note category or exclusion names is one something
# applies: the labeler, from a top-level key of its config, or a person, from
# a label ci-labels creates. A category on any other label stays empty.
release_config=".github/release.yml"
applied="$(grep -oP '^[a-z][a-z0-9_:-]*(?=:$)' .github/pr_labeler_config.yml
  grep -oP "gh label create '\K[^']+" "$commands_file")"
while read -r label; do
  [[ "$label" == '"*"' ]] && continue
  grep -qxF -- "$label" <<<"$applied" \
    || fail "$release_config names the label $label, which neither the labeler nor ci-labels creates"
done < <(awk '
  { indent = match($0, /[^ ]/) - 1 }
  /^ *labels:$/ { f = indent; next }
  f && indent > f && /^ *- / { print $2; next }
  f && indent > f && /^ *#/ { next }
  { f = 0 }' "$release_config")

# The dev image is checked as ci.yml's dev-image job, from the plan, on the
# paths of its table above; a workflow of its own would build it a second time,
# on path filters of its own. The production images are the same, below.
[[ ! -e .github/workflows/image.yml ]] \
  || fail ".github/workflows/image.yml exists: the dev image is checked as the dev-image job of .github/workflows/ci.yml, from the plan"
[[ ! -e .github/workflows/containers.yml ]] \
  || fail ".github/workflows/containers.yml exists: the production images are checked as the images job of .github/workflows/ci.yml, from the plan"


# A workflow that runs only in a full run: on the monthly cron, the one
# .github/ci.toml's [schedule] names as `full` and ci.yml carries, by hand,
# and on a pull request labeled ci:full and not ci:skip. It has no push
# trigger and no path filter, and every job carries the guard that skips any
# other pull request, which starts no runner. The monthly run, not every
# push, is the net it casts.
ci_full="$(python3 -c 'import sys, tomllib; print(tomllib.load(open(sys.argv[1], "rb")).get("schedule", {}).get("full", ""))' .github/ci.toml 2>/dev/null || true)"
[[ -n "$ci_full" ]] || fail ".github/ci.toml has no [schedule] full cron: the monthly full run's time is not named"
ci_cron="\"$ci_full\""
full_run_guard="github.event_name != 'pull_request' || (contains(github.event.pull_request.labels.*.name, 'ci:full') && !contains(github.event.pull_request.labels.*.name, 'ci:skip'))"
full_run_only() {
  local workflow="$1" triggers jobs job crons
  if [[ ! -f "$workflow" ]]; then
    fail "$workflow is missing"
    return 0
  fi
  # The keys of the "on" block, one per line, sorted.
  triggers="$(awk '/^"on":/ {f=1; next} f && /^[^ #]/ {f=0} f && /^  [a-z_]+:/ {sub(/:.*/, ""); sub(/^ +/, ""); print}' "$workflow" | sort | paste -sd ' ')"
  # The schedule trigger is live or commented out, as the scaffold's `init
  # --schedule` chose; either way the monthly cron line is in the file, so the
  # answer can be changed later (its `update --schedule`).
  [[ "$triggers" == "pull_request schedule workflow_dispatch" || "$triggers" == "pull_request workflow_dispatch" ]] \
    || fail "$workflow runs on ${triggers:-nothing}: a full-run workflow runs on pull_request, workflow_dispatch and, where the repository has scheduled runs, schedule, and on nothing else, a push included"
  if [[ "$triggers" == "pull_request workflow_dispatch" ]]; then
    grep -qxF -- "  # schedule:" "$workflow" \
      || fail "$workflow has neither a schedule trigger nor the commented-out one the scaffold turns on"
  fi
  if grep -qE '^ +paths(-ignore)?:' "$workflow"; then
    fail "$workflow has a path filter: a full-run workflow runs whatever changed"
  fi
  grep -qxF -- "    types: [opened, synchronize, reopened, ready_for_review]" "$workflow" \
    || fail "$workflow's pull_request trigger does not run on opened, synchronize, reopened and ready_for_review"
  if [[ "$ci_cron" == '""' ]] || ! grep -qxE -- "(    |  #   )- cron: ${ci_cron//\*/\\*}" "$workflow"; then
    fail "$workflow carries no monthly cron line, live or commented out, the \`full\` of .github/ci.toml's [schedule] (${ci_cron})"
  fi
  crons="$(grep -cE '^ +(#   )?- cron:' "$workflow" || true)"
  [[ "$crons" -eq 1 ]] \
    || fail "$workflow has $crons cron lines: a full-run workflow runs on the monthly cron alone"
  if awk '/^"on":/ {f=1; next} f && /^[^ #]/ {f=0} f && /^ +branches(-ignore)?:/ {found=1} END {exit !found}' "$workflow"; then
    fail "$workflow filters a trigger by branch: a full-run workflow runs on every pull request labeled ci:full"
  fi
  # Every job, each with the if: line it carries, if any.
  jobs="$(awk '/^jobs:/ {f=1; next} f && /^[^ #]/ {f=0} f && /^  [A-Za-z0-9_-]+:/ {name=$1; sub(/:$/, "", name); print "job " name} f && /^    if: / {print "if " name " " substr($0, 9)}' "$workflow")"
  [[ -n "$jobs" ]] || fail "$workflow has no job"
  while read -r job; do
    grep -qxF -- "if $job $full_run_guard" <<< "$jobs" \
      || fail "$workflow's $job job does not run only on a schedule, by hand, or on a pull request labeled ci:full and not ci:skip"
  done < <(sed -n 's/^job //p' <<< "$jobs")
  return 0
}

# .bazelversion is the copy of BAZEL_VERSION that Bazel's launchers and
# bazelisk read.
bazelversion="$(tr -d '[:space:]' < .bazelversion 2>/dev/null || true)"
[[ "$bazelversion" == "${BAZEL_VERSION:-}" ]] \
  || fail ".bazelversion is ${bazelversion:-missing} but $toolchain says BAZEL_VERSION=${BAZEL_VERSION:-}"

# clang-format wraps C++ where editors do.
clang_width="$(grep -oP '^ColumnLimit:\s*\K\d+' .clang-format || true)"
editor_cpp_width="$(awk '/^\[\*\.\{c,cc,cpp,h,hpp\}\]/{f=1;next} /^\[/{f=0} f && /max_line_length/{print $3}' .editorconfig)"
[[ -n "$clang_width" ]] || fail ".clang-format has no ColumnLimit"
[[ "$clang_width" == "$editor_cpp_width" ]] \
  || fail ".clang-format ColumnLimit (${clang_width:-none}) != .editorconfig C++ max_line_length (${editor_cpp_width:-none})"

# The C++ packages come from one list on every machine that installs them.
cpp_packages="containers/packages/ubuntu-cpp.txt"
for installer_file in "$dockerfile" tools/dev/bootstrap.sh tools/dev/online-session-setup.sh "$setup_action"; do
  grep -Fq -- "$cpp_packages" "$installer_file" \
    || fail "$installer_file does not install $cpp_packages"
done

# The sanitizers run in a full run only, as coverage does: the AddressSanitizer
# and UndefinedBehaviorSanitizer targets on the full-run cron, by hand, and on a
# pull request labeled ci:full. No push runs them by default, only one with a cause.
full_run_only .github/workflows/sanitizers.yml

# Each sanitizer target runs in a step of its own, and the dispatch input
# chooses it in that step's if: alone. The input is read nowhere else: a run:
# block that interpolated a dispatched string would hand it to a shell.
sanitizers_wf=".github/workflows/sanitizers.yml"
if [[ -f "$sanitizers_wf" ]]; then
  grep -qxF -- "        options: [all, asan, ubsan, tsan]" "$sanitizers_wf" \
    || fail "$sanitizers_wf's sanitizer input does not offer the choices all, asan, ubsan and tsan"
  declare -A sanitizer_if=(
    [sanitize-cpp-asan]="github.event_name != 'workflow_dispatch' || inputs.sanitizer == 'all' || inputs.sanitizer == 'asan'"
    [sanitize-cpp-ubsan]="(success() || failure()) && (github.event_name != 'workflow_dispatch' || inputs.sanitizer == 'all' || inputs.sanitizer == 'ubsan')"
    [sanitize-cpp-tsan]="github.event_name == 'workflow_dispatch' && inputs.sanitizer == 'tsan'"
  )
  # One line per step that runs something: its run: value, a tab, its if:.
  sanitizer_steps="$(awk '
    /^      - / { if (run != "") print run "\t" cond; run = ""; cond = ""; sub(/^      - /, "        ") }
    /^        if: / { cond = substr($0, 13) }
    /^        run: / { run = substr($0, 14) }
    END { if (run != "") print run "\t" cond }
  ' "$sanitizers_wf")"
  seen=" "
  while IFS=$'\t' read -r run cond; do
    [[ -n "$run" ]] || continue
    target="${run#python3 -m tools.ci.targets run }"
    if [[ "$run" != "python3 -m tools.ci.targets run "* || -z "${sanitizer_if[$target]:-}" ]]; then
      fail "$sanitizers_wf runs '$run', which is not one of the sanitizer targets"
      continue
    fi
    [[ "$cond" == "${sanitizer_if[$target]}" ]] \
      || fail "$sanitizers_wf runs $target under 'if: $cond', not the guard its choice names: ${sanitizer_if[$target]}"
    seen+="$target "
  done <<< "$sanitizer_steps"
  for target in "${!sanitizer_if[@]}"; do
    [[ "$seen" == *" $target "* ]] \
      || fail "$sanitizers_wf does not run $target in a step of its own"
  done
  while IFS= read -r line; do
    [[ "$line" == *'inputs.'* ]] || continue
    [[ "$line" =~ ^[[:space:]]+if:[[:space:]] ]] \
      || fail "$sanitizers_wf reads its inputs outside an if: line: $line"
  done < "$sanitizers_wf"
fi

# The AddressSanitizer run before a C++ push turns every feature flag on, so
# the paths the flags switch are checked too. Its flags are written once, in
# sanitize-cpp-asan's recipe or mapped command, and the sanitizers skill names
# that target instead: each bool_flag tools/bazel/features/BUILD.bazel defines
# must be on in it.
features_build="tools/bazel/features/BUILD.bazel"
mapfile -t feature_flags < <(awk '/^bool_flag\(/ {f=1} f && /name = "/ {match($0, /"[^"]+"/); print substr($0, RSTART + 1, RLENGTH - 2); f=0}' "$features_build" 2>/dev/null)
if ! has_target sanitize-cpp-asan; then
  fail "$commands_file has no sanitize-cpp-asan target: the AddressSanitizer run with every $features_build bool_flag on is named there"
else
  asan_recipe="$(recipe sanitize-cpp-asan)"
  flags_on="$(grep -oE -- '--//tools/bazel/features:[A-Za-z0-9_]+=true' <<< "$asan_recipe" | sed 's/^--\/\/tools\/bazel\/features://; s/=true$//' || true)"
  for flag in "${feature_flags[@]}"; do
    grep -qxF -- "$flag" <<< "$flags_on" \
      || fail "sanitize-cpp-asan in $commands_file does not turn $features_build's $flag on: add --//tools/bazel/features:$flag=true to it"
  done
  # A flag the recipe turns on that the file no longer defines makes Bazel
  # refuse the run, so it fails here instead of in the monthly run.
  while read -r flag; do
    [[ -n "$flag" ]] || continue
    [[ " ${feature_flags[*]} " == *" $flag "* ]] \
      || fail "sanitize-cpp-asan in $commands_file turns on $flag, which $features_build does not define"
  done <<< "$flags_on"
fi

# The sanitizers skill names the targets that run the sanitizers locally,
# and writes no feature-flag command of its own: the flags live in
# sanitize-cpp-asan's command.
sanitizers_skill=".agents/skills/sanitizers/SKILL.md"
for target in sanitize-cpp-asan sanitize-cpp-ubsan; do
  grep -qF -- "make $target" "$sanitizers_skill" \
    || fail "$sanitizers_skill does not name make $target: a local run is that target, not its flags"
done
if grep -qF -- '--//tools/bazel/features:' "$sanitizers_skill"; then
  fail "$sanitizers_skill writes a feature flag: name make sanitize-cpp-asan, whose recipe holds the flags"
fi

# Coverage is a net: it runs only in a full run, and needs no path list.
full_run_only .github/workflows/coverage.yml

# The bindings' hermetic Python is the interpreter uv uses, and their wheels
# are tagged for it.
python_version="$(tr -d '[:space:]' < .python-version 2>/dev/null || true)"
while read -r pinned; do
  [[ "$pinned" == "$python_version" ]] \
    || fail "MODULE.bazel pins Python $pinned for the bindings but .python-version says ${python_version:-nothing}"
done < <(grep -oP '^\s*python_version = "\K[^"]+' MODULE.bazel)
python_tag="$(grep -oP '^PYTHON_TAG = "\K[^"]+' tools/bazel/pybind.bzl || true)"
[[ "$python_tag" == "cp${python_version//./}" ]] \
  || fail "tools/bazel/pybind.bzl's PYTHON_TAG is ${python_tag:-missing} but .python-version says $python_version"

# actionlint is installed from a pinned release everywhere. Its download
# script on the main branch takes `latest`, which is how CI comes to run a
# version the toolchain file never named.
while read -r file; do
  fail "$file installs actionlint from its main-branch script; install the ACTIONLINT_VERSION release instead"
done < <(grep -rlF 'rhysd/actionlint/main/scripts' .github .devcontainer tools/dev containers 2>/dev/null || true)

# The shellcheck binary comes from its pinned release too: apt carries the
# distribution's version, which is how a devcontainer comes to lint with
# another shellcheck than CI. Continuation lines are joined first, so a
# package list wrapped over several lines is read as one command.
while IFS= read -r -d '' file; do
  if grep -qE 'apt(-get)? install.*\bshellcheck\b' \
    < <(sed -e ':a' -e '/\\$/{N;s/\\\n//;ba}' "$file"); then
    fail "$file installs shellcheck from apt; install the SHELLCHECK_VERSION release instead"
  fi
done < <(find .github .devcontainer tools/dev containers -type f -print0 2>/dev/null)

# A vendor install script piped into a shell runs whatever it serves that
# day; every download goes through the installer and its checksums.
while IFS= read -r -d '' file; do
  if grep -qE 'curl[^|]*\|[[:space:]]*(sudo[[:space:]]+)?(ba)?sh\b' "$file"; then
    fail "$file pipes a download into a shell; add the tool to $installer with a checksum instead"
  fi
done < <(find .github .devcontainer tools/dev containers -type f -print0 2>/dev/null)

# --- 7b: the devcontainer cannot reach the host ---------------------------
# An agent runs inside the devcontainer with the developer's permissions. A
# Docker socket, the host's SSH keys, a privileged container, extra
# capabilities or the host network would each hand it the host. The comments
# that explain their absence are skipped; everything else may not name them.
devcontainer=".devcontainer/devcontainer.json"
if [[ -f "$devcontainer" ]]; then
  for forbidden in 'docker.sock' '.ssh' '"privileged"' 'capAdd' 'cap_add' 'SYS_PTRACE' '--network=host' '--net=host' '--privileged'; do
    if grep -Fq -- "$forbidden" <<<"$(grep -vE '^[[:space:]]*//' "$devcontainer")"; then
      fail "$devcontainer names $forbidden; the devcontainer must not reach the host"
    fi
  done
fi

# --- 8: Python packages do not cross-import implicitly -------------------
# The layout promises every package imports on its own, which is what keeps a
# later move to Bazel from being a restructure. A relative import that climbs
# out of its own package breaks that promise. A file d directories below
# python/<pkg>/ may use d + 1 leading dots, so the module resolves each import
# against its file's own depth; it uses the standard library alone.
if [[ -d python ]]; then
  if ! python3 -m tools.quality.determinism --scan relative-imports; then
    fail "a Python file imports above its own package (see the matches above)"
  fi
fi

# --- 8b: no tracked shell script pipes into an early-exiting grep ---------
# `producer | grep -q pattern` ends at grep's first match, and a producer that
# is still writing then dies of SIGPIPE. Under `set -o pipefail` that makes the
# pipeline fail although the pattern matched, whenever the producer writes
# again after grep has exited -- `printf '%s\n'` writes each line on its own,
# so even a four-line list can -- and the same run passed or failed with
# timing: generate-claude-adapters.sh and `make agents-check` failed
# intermittently. The scan names each pipe with its file and line; the fix
# reads the input from a file, a here-string or a process substitution, or
# loops over the values.
if ! python3 -m tools.quality.determinism --scan quiet-grep-pipes; then
  fail "a tracked shell script pipes into grep -q (see the matches above)"
fi

# --- 8c: no test runner retries a failed test ---------------------------
# A check recorded as passed, by CI or by a local run, has to have passed
# on its first attempt. Bazel's --flaky_test_attempts or `flaky = True`,
# pytest's --reruns or a pytest-rerunfailures dependency, and a Vitest `retry`
# or Playwright `retries` setting each run a failed test again and report the
# run green, so the record would hide the failure it was meant to show. The
# scan names each setting with its file and line; the fix removes the setting
# and repairs the test.
if ! python3 -m tools.quality.determinism --scan test-retries; then
  fail "a tracked configuration makes a test runner retry a failed test (see the matches above)"
fi

# --- 8d: [ci_only] lists every workflow only CI can run -------------------
# A workflow that runs on a pull request only when its changed files match a
# `paths:` filter, and that a `ci:skip` label skips, is a check no `make` target
# proves, so a local proof cannot stand in for it. `.github/ci.toml`'s
# `[ci_only]` table names those workflows, and the verdict for `ci:skip` reads
# it. The check names each path-filtered workflow with a guard the table does
# not list, and each listed workflow that does not exist.
if ! python3 -m tools.ci.workflows check; then
  fail ".github/ci.toml's [ci_only] table does not match the path-filtered workflows (see the messages above)"
fi

# --- 8e: no committed test configuration lets a focused test pass ----------
# A `test.only` or `it.only` makes the runner skip every other test and report
# the run green, so a proof naming that target would have run one test. A
# Playwright config must set `forbidOnly: true` and each Vitest config under
# `apps/` and `packages/` `allowOnly: false`, so the run fails locally as it does
# in CI rather than only under the `CI` variable. The scan names each config
# that does not, with its file and line.
if ! python3 -m tools.quality.determinism --scan focused-tests; then
  fail "a tracked web test configuration lets a focused test pass a run (see the matches above)"
fi

# --- 9: the lint gate lints the workflows --------------------------------
# actionlint was a pre-commit hook only, so CI installed it and never ran it:
# a broken workflow reached a pull request unlinted. The gate's lint step is
# what CI runs, so it has to reach actionlint for the workflows to be linted at
# all.
read -ra lint_step <<<"$(python3 -m tools.ci.targets steps | sed -n 's/^lint //p')"
contains lint-actions "${lint_step[@]}" \
  || fail "the gate's lint step does not name lint-actions"
if [[ -f Makefile ]]; then
  grep -qE '^lint: \$\(LINT\)' Makefile \
    || fail "Makefile's lint target does not run the LINT list"
fi
if has_target lint-actions; then
  grep -qE '(^|[;&|[:space:]])actionlint\b' <<<"$(recipe lint-actions)" \
    || fail "lint-actions in $commands_file does not run actionlint"
else
  fail "$commands_file declares no lint-actions target"
fi

# --- 10: the plan says what each gate step runs ---------------------------
# Labels are read when a run starts. A label event must not start one: a run
# that skips its job would cancel the run in flight and leave a skipped check
# in its place, which reads as passing.
ci=".github/workflows/ci.yml"
grep -qE '^    types: \[opened, synchronize, reopened, ready_for_review\]$' "$ci" \
  || fail "$ci's pull_request types are not exactly opened, synchronize, reopened and ready_for_review"
# The scheduled runs are a repository's choice (the scaffold's `init --schedule`):
# the trigger and its two cron lines, the weekly one and the monthly full one,
# whose cron is the `full` of .github/ci.toml's [schedule], are in ci.yml live
# or commented out, so the answer can be changed later. A manual run is the way
# to ask for the full gate by hand, so that trigger stays. The weekly time is a
# repository's to change; the monthly line must match the table.
ci_crons="$(grep -cE '^ +(#   )?- cron:' "$ci" || true)"
[[ "$ci_crons" -eq 2 ]] \
  || fail "$ci has $ci_crons cron lines, live or commented out: exactly two, the weekly run and the monthly full run"
if [[ "$ci_cron" == '""' ]] || ! grep -qxE -- "(    |  #   )- cron: ${ci_cron//\*/\\*}" "$ci"; then
  fail "$ci has no cron line equal to the \`full\` of .github/ci.toml's [schedule] (the monthly cron)"
fi
if grep -qxF -- "  schedule:" "$ci"; then
  grep -qxF -- "    - cron: $ci_cron" "$ci" \
    || fail "$ci's schedule trigger is live without the monthly full run"
elif grep -qE '^    - cron:' "$ci"; then
  fail "$ci has a live cron line but no schedule trigger"
fi
grep -qxF -- "  workflow_dispatch:" "$ci" \
  || fail "$ci does not keep the workflow_dispatch trigger: the manual full run"
# One job's lines: from its `  <name>:` line under jobs: to the next job's,
# or nothing when the workflow has no such job. Each pin below reads the job
# it is about, so a line that moved to the wrong job fails.
job_block() {
  awk -v want="  $2:" '
    /^[^ #]/ { inside = 0 }
    /^  [^ #]/ { inside = ($0 == want) }
    inside
  ' "$1"
}
plan_job="$(job_block "$ci" plan)"
gate_job="$(job_block "$ci" gate)"
[[ -n "$plan_job" ]] || fail "$ci has no plan job: nothing decides what the gate runs"
[[ -n "$gate_job" ]] || fail "$ci has no gate job"
# Pinned exactly: a looser match passed an inverted skip condition. ci:skip
# skips plan, and with it every job that needs plan, the gate included, which
# runs under always() but not for a plan that was skipped.
skip_guard="github.event_name != 'pull_request' || !contains(github.event.pull_request.labels.*.name, 'ci:skip')"
grep -qxF -- "    if: $skip_guard" <<< "$plan_job" \
  || fail "$ci's plan job does not skip exactly a pull request labeled ci:skip"
# The gate needs plan and runs whatever plan's result, but for a plan that was
# skipped: a gate skipped because plan failed is a required check that reads as
# passing. So it runs under always(), and its first step, before anything else,
# fails it when plan did not succeed or set no mode, which a plan that
# succeeded always sets. Each line is pinned exactly: `|| exit 1` would pass
# whenever the message printed.
# The gate runs unless the plan was skipped, so a plan that waited on a skipped
# job would skip the gate into a pass: the plan job needs nothing.
if grep -qE '^    needs:' <<< "$plan_job"; then
  fail "$ci's plan job has needs: a skipped job it waited on would skip the plan, and the gate with it"
fi
grep -qxF -- "    needs: plan" <<< "$gate_job" \
  || fail "$ci's gate job does not need the plan job"
grep -qxF -- "    if: always() && needs.plan.result != 'skipped'" <<< "$gate_job" \
  || fail "$ci's gate job does not run under always() unless the plan was skipped: a failed or cancelled plan would skip it into a pass"
first_step="$(awk '/^      - /{ n++ } n == 1' <<< "$gate_job")"
grep -qxF -- "        if: needs.plan.result != 'success' || needs.plan.outputs.mode == ''" <<< "$first_step" \
  || fail "$ci's gate job does not start with a step that runs when the plan job did not succeed or set no mode"
# shellcheck disable=SC2016 # the workflow's own text, $RESULT unexpanded
grep -qxF -- '        run: echo "::error::The plan job ended as $RESULT or set no mode, so nothing says what the gate runs; its log says why."; exit 1' <<< "$first_step" \
  || fail "$ci's gate job's first step does not fail the job when the plan job did not succeed"
# A step or job that continues on error turns a failure into a pass: the plan
# check, and each make step, would fail and leave the gate green.
if grep -qE '^[[:space:]]*continue-on-error:' <<< "$gate_job"; then
  fail "$ci's gate job continues on error somewhere: a failed step would leave the gate passing"
fi
# The concurrency group: the schedule has one of its own, a manual run one per
# ref, and every other run one per ref. cancel-in-progress is on for any ref but
# main, so a manual run sharing one group across branches would cancel a manual
# run on another branch, and one sharing a group with a push could be replaced
# by it while it waits. Pinned exactly: a looser match passed the shared group.
group_line="  group: ci-\${{ github.event_name == 'schedule' && 'schedule' || github.event_name == 'workflow_dispatch' && format('workflow_dispatch-{0}', github.ref) || github.ref }}"
grep -qxF -- "$group_line" "$ci" \
  || fail "$ci's concurrency group does not give the schedule its own group and a manual run one per ref: a manual run on a branch could cancel a run on main"
# tools/ci/scope.py plans, and its tests hold the decision: a draft runs
# lint and formatting, a ready pull request everything.
# An area label narrows a ready pull request's gate.
# It reads the changed files from the checked-out commit and its first
# parent, a pull request's merge commit and its base or a push's first parent,
# and a pull request's proof from the merge commit's second parent.
grep -qxF -- "          fetch-depth: 2" <<< "$plan_job" \
  || fail "$ci's plan job does not fetch the checked-out commit's first parent"
# It runs as a module, from the checkout, to import tools.ci.proof, and takes
# the steps argument from the array the step builds, empty without the proof.
grep -qF -- "python3 -m tools.ci.scope plan" <<< "$plan_job" \
  || fail "$ci's plan job does not run python3 -m tools.ci.scope plan"
steps_line="            \"\${steps[@]}\" \\"
grep -qxF -- "$steps_line" <<< "$plan_job" \
  || fail "$ci's plan job does not expand the steps array into the scope.py plan command"
# It reads the steps' leaves `make -s ci-steps` prints from a file, to compare a
# proof to.
# shellcheck disable=SC2016 # the workflow's own text, $RUNNER_TEMP unexpanded
grep -qF -- '--steps "$RUNNER_TEMP/ci-steps.txt"' <<< "$plan_job" \
  || fail "$ci's plan job does not pass the steps' leaves to the plan with --steps"
# The gate decides nothing itself: a second decision could disagree with plan's.
if grep -qF -- "tools.ci.scope" <<< "$gate_job"; then
  fail "$ci's gate job runs tools/ci/scope.py itself instead of reading the plan job's outputs"
fi
# Every output the gate reads is mapped from plan's step: an unmapped one reads
# as empty, which skips its step into a pass.
for output in mode agents setup lint format typecheck test build changed; do
  grep -qxF -- "      $output: \${{ steps.scope.outputs.$output }}" <<< "$plan_job" \
    || fail "$ci's plan job does not output the plan's $output"
done
# The changed-file list narrows a run, so how the gate gets it is pinned. It is
# a pull request's file names, which a person chose: interpolated into a
# script with ${{ }} it would run as shell. So the one place the plan's output
# may appear is a CHANGED_JSON entry directly under a step's env: map, which
# the shell reads as data, besides the plan job's own outputs: mapping. The check is structural, not textual: it tracks
# each line's parent key and whether the line sits inside a block scalar such
# as `run: |`, and it matches the output in any case and in index syntax
# (outputs['changed'], needs['plan']), since GitHub's expressions accept both.
changed_uses="$(awk '
  {
    line = $0
    if (line ~ /^[[:space:]]*$/) next
    match(line, /^ */); indent = RLENGTH
    if (scalar && indent > scalar_indent) { inscalar = 1 } else { scalar = 0; inscalar = 0 }
    while (depth > 0 && indent <= stack_indent[depth]) depth--
    lower = tolower(line)
    hit = (lower ~ /outputs[[:space:]]*(\.[[:space:]]*changed|\[[[:space:]]*["\047]changed["\047][[:space:]]*\])/ || lower ~ /needs[[:space:]]*\[/)
    if (hit) {
      ok = (!inscalar && depth > 0 && stack_key[depth] == "env" && line ~ /^ +CHANGED_JSON: \$\{\{ needs\.plan\.outputs\.changed \}\}$/) \
        || (!inscalar && depth > 0 && stack_key[depth] == "outputs" && line == "      changed: ${{ steps.scope.outputs.changed }}")
      print (ok ? "ok" : "bad") "\t" NR "\t" line
    }
    if (!inscalar) {
      key = line; sub(/^ *(- )?/, "", key)
      if (key ~ /^[A-Za-z0-9_-]+:/) {
        name = key; sub(/:.*/, "", name)
        rest = key; sub(/^[^:]*:[[:space:]]*/, "", rest)
        if (rest == "" ) { depth++; stack_indent[depth] = indent; stack_key[depth] = name }
        else if (rest ~ /^[|>][-+0-9]*$/) { scalar = 1; scalar_indent = indent }
      }
    }
  }
' "$ci")"
while IFS=$'\t' read -r verdict number text; do
  [[ "$verdict" == ok ]] \
    || fail "$ci:$number uses the plan's changed output other than as a step's CHANGED_JSON env value: '$text'; a changed file's name must never be interpolated into a script"
done <<< "$changed_uses"
# The Lint and Tests steps' scripts, line for line. The Lint step writes the
# list to a file only when the list is not empty and hands make that file, so
# a whole-tree run is never narrowed and a narrowed one always reaches make.
# The Tests step hands it to test-cpp alone, in a make of its own: make
# exports a command-line variable into every recipe and nested make, and the
# Python suites, which test the narrowing itself, must not see it.
# shellcheck disable=SC2016 # the workflow's own text, unexpanded
want_lint='          if [ -n "$CHANGED_JSON" ]; then
            printf '"'"'%s'"'"' "$CHANGED_JSON" > "$RUNNER_TEMP/changed.json"
            set -- "CHANGED_FILES=$RUNNER_TEMP/changed.json"
          else
            set --
          fi
          read -ra targets <<< "$TARGETS" && python3 -m tools.ci.targets run "$@" "${targets[@]}"'
# shellcheck disable=SC2016 # the workflow's own text, unexpanded
want_tests='          read -ra targets <<< "$TARGETS"
          whole=()
          narrowed=()
          for target in "${targets[@]}"; do
            if [ "$target" = test-cpp ] && [ -n "$CHANGED_JSON" ]; then
              narrowed+=("$target")
            else
              whole+=("$target")
            fi
          done
          if [ "${#whole[@]}" -gt 0 ]; then
            python3 -m tools.ci.targets run "${whole[@]}"
          fi
          if [ "${#narrowed[@]}" -gt 0 ]; then
            printf '"'"'%s'"'"' "$CHANGED_JSON" > "$RUNNER_TEMP/changed.json"
            python3 -m tools.ci.targets run "CHANGED_FILES=$RUNNER_TEMP/changed.json" "${narrowed[@]}"
          fi'
# The Types step hands it to typecheck-cpp alone, the same way.
# shellcheck disable=SC2016 # the workflow's own text, unexpanded
want_types='          read -ra targets <<< "$TARGETS"
          whole=()
          narrowed=()
          for target in "${targets[@]}"; do
            if [ "$target" = typecheck-cpp ] && [ -n "$CHANGED_JSON" ]; then
              narrowed+=("$target")
            else
              whole+=("$target")
            fi
          done
          if [ "${#whole[@]}" -gt 0 ]; then
            python3 -m tools.ci.targets run "${whole[@]}"
          fi
          if [ "${#narrowed[@]}" -gt 0 ]; then
            printf '"'"'%s'"'"' "$CHANGED_JSON" > "$RUNNER_TEMP/changed.json"
            python3 -m tools.ci.targets run "CHANGED_FILES=$RUNNER_TEMP/changed.json" "${narrowed[@]}"
          fi'
for pair in "Lint:$want_lint" "Types:$want_types" "Tests:$want_tests"; do
  step="${pair%%:*}" want_run="${pair#*:}"
  step_text="$(awk -v want="      - name: $step" '$0 == want { inside = 1; print; next } /^      - / { inside = 0 } inside' <<< "$gate_job")"
  [[ -n "$step_text" ]] || fail "$ci's gate job has no $step step"
  # shellcheck disable=SC2016 # the workflow's own text, unexpanded
  grep -qxF -- '          CHANGED_JSON: ${{ needs.plan.outputs.changed }}' <<< "$step_text" \
    || fail "$ci's $step step does not read the plan's changed output through env:"
  step_run="$(awk '/^        run: \|$/ { inside = 1; next } inside && /^          / { print; next } inside { exit }' <<< "$step_text")"
  [[ "$step_run" == "$want_run" ]] \
    || fail "$ci's $step step's script is not exactly the one that passes CHANGED_FILES from the changed output"
done
# CHANGED_FILES is named nowhere else in the workflow: a job's or the
# workflow's env: would narrow every run, a push to main included. Only the
# gate job's Lint, Types and Tests steps may name it, and any line indented less
# than a step's keys -- a job key, a job's env:, a workflow key -- ends a step.
while IFS= read -r number; do
  fail "$ci:$number names CHANGED_FILES outside the gate's Lint, Types and Tests steps"
done < <(awk '
  /^  [^ #]/ { ingate = ($0 == "  gate:") }
  /^([^ #-]| [^ #-]|  [^ #-]|   [^ #-]|    [^ #-]|     [^ #-])/ { allowed = 0 }
  /^      - / { allowed = ingate && ($0 == "      - name: Lint" || $0 == "      - name: Types" || $0 == "      - name: Tests") }
  /CHANGED_FILES/ && !allowed { print NR }
' "$ci")
# Which steps the plan steers: each of the five runs the targets it named
# for it, and only when it named some; the adapter check runs unless the proof
# names it, and the setup action unless nothing is left to run. A step
# starts at any list item under steps:, whatever key it writes first; the
# function prints "step:", the step's condition, "|" and its TARGETS value,
# or nothing when no step has that name.
step_condition() {
  awk -v want="$2" '
    function finish() { if (inside) { print "step:" cond "|" targets; found = 1 } }
    /^      - / { finish(); if (found) exit; inside = 0; cond = ""; targets = "" }
    /^      - |^        |^          / {
      line = $0; sub(/^      - |^        |^          /, "", line)
      if (line == "name: " want) inside = 1
      if (line ~ /^if: /) { cond = line; sub(/^if: */, "", cond) }
      if (line ~ /^TARGETS: /) { targets = line; sub(/^TARGETS: */, "", targets) }
    }
    END { if (!found) finish() }
  ' "$1"
}
# A project may narrow a gate step: .github/ci.toml's [gate.conditions] names a
# GitHub expression per gate output, and the step then reads the plan's
# condition joined to it, `<plan's> && (<expression>)`; an output the table does
# not name reads exactly the plan's. The table is read by the loader that
# validates it, which prints a "<output><TAB><expression>" line per key, or
# why the file cannot be read.
declare -A gate_extra=()
if gate_conditions="$(python3 -m tools.ci.scope gate-conditions 2>&1)"; then
  while IFS=$'\t' read -r key expression; do
    [[ -z "$key" ]] || gate_extra["$key"]="$expression"
  done <<< "$gate_conditions"
else
  fail "$ci_config's [gate.conditions] cannot be read: $gate_conditions"
fi
# gate_if <output>: the condition a gate step steered by that plan output reads.
gate_if() {
  local want="needs.plan.outputs.$1 != ''"
  if [[ -n "${gate_extra[$1]+set}" ]]; then
    want="$want && (${gate_extra[$1]})"
  fi
  printf '%s\n' "$want"
}
for pair in Lint:lint Formatting:format Types:typecheck Tests:test Build:build; do
  step="${pair%%:*}" output="${pair#*:}"
  want="step:$(gate_if "$output")|\${{ needs.plan.outputs.$output }}"
  [[ "$(step_condition <(printf '%s\n' "$gate_job") "$step")" == "$want" ]] \
    || fail "$ci's '$step' step does not run exactly the plan's $output targets, under the plan's condition joined to any in $ci_config's [gate.conditions]"
done
[[ "$(step_condition <(printf '%s\n' "$gate_job") "Generated artifacts reproduce")" == "step:$(gate_if agents)|" ]] \
  || fail "$ci's 'Generated artifacts reproduce' step does not run exactly when the plan's agents output says so, joined to any condition in $ci_config's [gate.conditions]"
# The setup action has no name; it is the step that uses it. Pinned like the
# others: a missing or looser condition installs the toolchain for a run a proof
# left nothing to do, or skips it for one that needs it.
grep -qxF -- "      - uses: ./.github/actions/setup" <<< "$gate_job" \
  || fail "$ci's gate job does not use the setup action"
[[ "$(grep -A1 -xF -- "      - uses: ./.github/actions/setup" <<< "$gate_job" | sed -n 2p)" == "        if: $(gate_if setup)" ]] \
  || fail "$ci's setup action does not run exactly when the plan's setup output says so, joined to any condition in $ci_config's [gate.conditions]"
# The gate's checkout, too: setup is set exactly when any step is left, so a
# fully proven run checks out nothing.
[[ "$(grep -A1 -E '^      - uses: actions/checkout@' <<< "$gate_job" | sed -n 2p)" == "        if: $(gate_if setup)" ]] \
  || fail "$ci's gate checkout does not run exactly when the plan's setup output says so, joined to any condition in $ci_config's [gate.conditions]"

# step_block <job's lines> <step name>: the lines of the step with that name,
# from its list item to the next one or the end of the job.
step_block() {
  awk -v want="$2" '
    function finish() { if (hit) printf "%s", lines; lines = ""; hit = 0 }
    /^      - / { finish(); inside = 1 }
    /^    [^ ]/ { finish(); inside = 0 }
    inside {
      lines = lines $0 "\n"
      line = $0; sub(/^      - |^        /, "", line)
      if (line == "name: " want) hit = 1
    }
    END { finish() }
  ' <<< "$1"
}
# check_plan_job <job> <step> <what the job runs>: ci.yml has the job, the plan
# maps its job_<job> output, it needs plan and runs exactly when the plan named
# targets for it, and its <step> step runs them with make, under no condition
# of its own. An unmapped output would read as empty and never run the job.
check_plan_job() {
  local job="$1" step="$2" what="$3" block step_lines
  block="$(job_block "$ci" "$job")"
  if [[ -z "$block" ]]; then
    fail "$ci has no $job job: nothing runs $what"
    return 0
  fi
  grep -qxF -- "      job_$job: \${{ steps.scope.outputs.job_$job }}" <<< "$plan_job" \
    || fail "$ci's plan job does not output the plan's job_$job: the $job job would never run"
  grep -qxF -- "    needs: plan" <<< "$block" \
    || fail "$ci's $job job does not need the plan job"
  grep -qxF -- "    if: needs.plan.outputs.job_$job != ''" <<< "$block" \
    || fail "$ci's $job job does not run exactly when the plan named targets for it"
  [[ "$(step_condition <(printf '%s\n' "$block") "$step")" == "step:|\${{ needs.plan.outputs.job_$job }}" ]] \
    || fail "$ci's $job '$step' step does not run exactly the plan's job_$job targets"
  step_lines="$(step_block "$block" "$step")"
  # shellcheck disable=SC2016 # the workflow's own text, $TARGETS unexpanded
  grep -qxF -- '        run: read -ra targets <<< "$TARGETS" && python3 -m tools.ci.targets run "${targets[@]}"' <<< "$step_lines" \
    || fail "$ci's $job '$step' step does not run the plan's targets with tools.ci.targets"
  if grep -qE '^[[:space:]]*continue-on-error:' <<< "$block"; then
    fail "$ci's $job job continues on error somewhere: a failed check would leave it passing"
  fi
}
# The dev image check is ci.yml's dev-image job.
check_plan_job dev-image "Dev image check" "the dev image check"


# --- 11: a library module never imports a command --------------------------
# Check 8 catches a relative import climbing out of a package; an absolute
# `import tools.x` is the other way to break the same promise. The direction
# is what matters: `tools/` composes libraries, so a library importing a
# command makes the command's own dependencies the library's. A package's
# test tree is excluded because nothing outside it imports it, so an import
# there reaches no consumer of the library; the pattern matches an indented
# import, inside a function, on purpose.
if [[ -d python ]]; then
  while IFS=: read -r file line text; do
    fail "$file:$line imports tools/ ($text): a library module may not import a command"
  done < <(grep -rnE '^[[:space:]]*(from|import)[[:space:]]+tools([.[:space:]]|$)' \
    --include='*.py' --exclude-dir=tests python/)
fi

# --- 12: an archived change folder reaches main ---------------------------
# A change's reasoning -- its decision log, its task outcomes, its reviews --
# lives in the folder `openspec archive` retires, and an online session sees
# only what main carries. Re-adding an ignore line would lose every future
# archive silently, so the assertion is about a path, not about any file now
# in it, and holds on a clone with no archive yet. It asks about a file inside
# the folder, not the folder itself: on a clone with no archive, Git cannot
# tell the folder is a directory, so `openspec/changes/archive/` would not
# match it and the check would stay green.
if git check-ignore -q openspec/changes/archive/a-change/proposal.md; then
  fail "openspec/changes/archive is ignored: an archived change's reasoning would reach no clone"
fi

# --- 13: the GPU switch's documented numbers are its constants' -------------
# libs/gpu states its default threshold and its win margin in prose; the
# constants in the headers are the source, so a document that names one must
# name its current value.
gpu_min_pixels="$(sed -n 's/^constexpr std::uint64_t kDefaultMinPixels = \([0-9]*\);.*/\1/p' \
  libs/gpu/include/gpu/backend.hpp)"
gpu_margin="$(sed -n 's/^constexpr double kGpuWinMargin = 0\.\([0-9]*\);.*/\1/p' \
  libs/gpu/include/gpu/calibration.hpp)"
if [[ -z "$gpu_min_pixels" || -z "$gpu_margin" ]]; then
  fail "libs/gpu/include/gpu: kDefaultMinPixels or kGpuWinMargin is no longer declared as the contract test reads it"
else
  spaced="$(printf '%s' "$gpu_min_pixels" | rev | sed 's/\([0-9]\{3\}\)/\1 /g' | rev | sed 's/^ //')"
  underscored="${spaced// /_}"
  grep -q "kDefaultMinPixels\` is $spaced pixels" libs/gpu/README.md \
    || fail "libs/gpu/README.md does not state kDefaultMinPixels as $spaced pixels"
  grep -q "min_pixels=$underscored" libs/gpu/python/README.md \
    || fail "libs/gpu/python/README.md does not state the default min_pixels as $underscored"
  grep -q "at most $gpu_margin % of the CPU time" libs/gpu/README.md \
    || fail "libs/gpu/README.md does not state the win margin as $gpu_margin %"
fi

if [[ "$failures" -gt 0 ]]; then
  echo "lint_contract_test: $failures failure(s)" >&2
  exit 1
fi
echo "lint_contract_test: ok"
