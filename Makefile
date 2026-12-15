# The canonical command surface. Every skill, every workflow and every
# document that names a command names one of these targets, so there is one
# place to change when the toolchain moves -- including when a repository
# switches its build backend: the targets stay, their recipes change.

SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
.DEFAULT_GOAL := help

UV ?= uv
# The targets `make ci-verify` verifies; empty means every leaf of the gate's steps,
# then the targets of each slow job the branch's changes against origin/main
# reach (docs/development/ci.md).
# `:=`, not `?=`: CI exports TARGETS to its gate steps, and an environment value
# must not choose what a local run verifies. The command line still overrides it.
TARGETS :=
BAZEL ?= bazel
# Extra flags for every Bazel command here, such as BAZEL_FLAGS=--config=clang.
# CI's own settings come from the runner's ~/.bazelrc, not from this.
BAZEL_FLAGS ?=
# The sanitizer `make sanitize-cpp` runs the suites under: asan, ubsan or tsan.
SANITIZER ?= asan
# clang-format as uv.lock pins it, so every machine formats alike: each
# LLVM release formats some construct differently, and an apt package
# follows whatever release the machine's distribution ships.
CLANG_FORMAT ?= $(UV) run clang-format
# The C++ and Bazel files the formatters read, without the paths in
# tools/quality/format-exclusions.txt.
CPP_FILES = python3 -m tools.cpp.sources cpp
BAZEL_FILES = python3 -m tools.cpp.sources bazel
# The directories the repository's own C++ packages live under
# (tools/cpp/roots.txt), as Bazel target patterns and as one query
# expression. A recipe assigns them to a shell variable first, so a roots
# file that does not parse fails the recipe instead of emptying the command.
CPP_PATTERNS = python3 -m tools.cpp.roots --patterns
CPP_UNIVERSE = python3 -m tools.cpp.roots --universe

# OpenSpec sends anonymous usage telemetry per command and checks npm for a
# newer release. Both are switched off for every invocation from this file
# rather than left to each developer to opt out of.
export OPENSPEC_TELEMETRY := 0
export OPENSPEC_NO_UPDATE_CHECK := 1

# Pinned in tools/openspec/package.json and locked in its package-lock.json,
# so no environment resolves a different version.
OPENSPEC := tools/openspec/node_modules/.bin/openspec

# The shell scripts every linter and the lint contract know about. The list is
# explicit, not a glob: a new script must be added here, which is the point --
# tools/quality/lint_contract_test.sh asserts every tracked .sh file appears.
SHELL_SCRIPTS := \
	.devcontainer/on-start.sh \
	tools/dev/bootstrap.sh \
	tools/dev/check-available.sh \
	tools/dev/dev-image-check.sh \
	tools/dev/doctor.sh \
	tools/dev/install-tools.sh \
	tools/dev/online-session-setup.sh \
	tools/dev/shell-profile.sh \
	tools/agents/generate-claude-adapters.sh \
	tools/agents/tests/skills_contract_test.sh \
	tools/quality/lint_contract_test.sh
SHELL_SCRIPTS += \
	tools/agents/tests/openspec_skills_test.sh \
	tools/agents/tests/openspec_schemas_test.sh
SHELL_SCRIPTS += tools/release/build.sh
SHELL_SCRIPTS += \
	.vscode/find_debug_targets.sh \
	tools/scripts/detect_bazel_features.sh \
	tools/scripts/setup_eth3d.sh \
	tools/scripts/setup_hpatches.sh \
	tools/scripts/setup_hypersim.sh \
	tools/scripts/setup_mdb_dataset.sh \
	tools/scripts/setup_wireframe.sh \
	tools/scripts/setup_york_urban.sh

# Every target is a verb, not a file. The aggregate verbs -- setup, lint,
# format, format-check, typecheck, test, build -- run the targets listed in
# these variables, and a module's block adds its own targets to them, so
# removing the block removes every mention of them.
PHONY := help setup setup-deps setup-py doctor dev-image-check \
         lint lint-py lint-shell lint-yaml lint-actions lint-spell \
         format format-py format-check format-check-py typecheck typecheck-py \
         test test-py build check \
         agents agents-check models-check project-check adr-check architecture-check proposals-check \
         skill-refs-check hollow-tests-check consent-check \
         ci-labels ci-steps clean
SETUP := setup-py
LINT := lint-py lint-shell lint-yaml lint-actions lint-spell
FORMAT := format-py
FORMAT_CHECK := format-check-py
TYPECHECK := typecheck-py
TESTS := test-py agents-check models-check project-check adr-check architecture-check proposals-check skill-refs-check hollow-tests-check consent-check
BUILD :=
PHONY += setup-openspec openspec openspec-validate openspec-status task-format-check \
         workflow-check preferences-check
SETUP += setup-openspec
TESTS += task-format-check workflow-check preferences-check \
         openspec-validate
PHONY += lint-cpp format-cpp format-check-cpp typecheck-cpp test-cpp build-cpp \
         sanitize-cpp sanitize-cpp-asan sanitize-cpp-ubsan sanitize-cpp-tsan \
         coverage-cpp bench-cpp compile-commands cpp-roots cpp-roots-check \
         prefetch-cpp doc-check-cpp
LINT += lint-cpp
FORMAT += format-cpp
FORMAT_CHECK += format-check-cpp
TYPECHECK += typecheck-cpp doc-check-cpp
TESTS += test-cpp cpp-roots-check py-test-exit-check license-check core-build
BUILD += build-cpp
PHONY += wheel bindings-lock
PHONY += bindings-env
PHONY += docs-cpp
BUILD += docs-cpp
PHONY += release-files
PHONY += format-notebooks format-check-notebooks test-notebooks
FORMAT += format-notebooks
FORMAT_CHECK += format-check-notebooks
TESTS += test-notebooks
.PHONY: $(PHONY)

help: ## Show this help
	@grep -hE '^[a-zA-Z0-9_-]+:.*## ' $(MAKEFILE_LIST) \
		| awk 'BEGIN{FS="## "}{split($$1, t, ":"); printf "  \033[36m%-20s\033[0m %s\n", t[1], $$2}'

## --- the template --------------------------------------------------------


## --- setup ---------------------------------------------------------------

setup: setup-deps ## Install every dependency and the git hooks
	$(UV) run pre-commit install
# The feature flags for what this machine has, Qt5, OpenGL and CUDA, into the
# gitignored .bazelrc.user; a file already there is the developer's and is kept.
	[ -f .bazelrc.user ] || tools/scripts/detect_bazel_features.sh
# Once setup-deps has synced the .venv. Not in SETUP: setup-deps is what CI's
# setup action runs, and a job that tests no Python must not build the C++.
	$(MAKE) --no-print-directory bindings-env

setup-deps: $(SETUP) ## Install every dependency from its lockfile, without git hooks

setup-py: ## Sync the Python environment from uv.lock
	$(UV) sync --all-groups --locked

setup-openspec: ## Install the pinned OpenSpec CLI from its lockfile
	npm ci --prefix tools/openspec --no-audit --no-fund


doctor: ## Report installed tool versions against the pinned ones
	bash tools/dev/doctor.sh

dev-image-check: ## Build the dev image and run setup-deps, doctor and check inside it (needs Docker)
	tools/dev/dev-image-check.sh

## --- lint and format -----------------------------------------------------

lint: $(LINT) ## Run every linter

# CHANGED_FILES names a file holding a JSON list of the paths a pull request
# changes (tools/ci/changed.py). With it set, the linters that read one file
# at a time -- lint-py, lint-shell, lint-yaml, lint-spell and lint-cpp -- lint
# only the listed paths; lint-actions and lint-web always read the whole
# tree.
# Unset or empty, every linter reads the whole tree.
CHANGED_FILES ?=
CHANGED := $(UV) run python -m tools.ci.changed run

lint-py: ## Lint Python (ruff)
ifneq ($(strip $(CHANGED_FILES)),)
	$(CHANGED) py
else
	$(UV) run ruff check --force-exclude .
endif

lint-shell: ## Lint shell scripts (shellcheck)
	# -x follows sourced files, so a script reading
	# containers/packages/toolchain.env is checked against it.
ifneq ($(strip $(CHANGED_FILES)),)
	$(CHANGED) shell -- $(SHELL_SCRIPTS)
else
	shellcheck -x $(SHELL_SCRIPTS)
endif

lint-yaml: ## Lint YAML (yamllint)
ifneq ($(strip $(CHANGED_FILES)),)
	$(CHANGED) yaml
else
	$(UV) run yamllint -c .yamllint.yml .
endif

lint-actions: ## Lint the GitHub workflows (actionlint)
	# actionlint reads .github/workflows/ on its own, checks each step that
	# calls a local action against that action's inputs, and runs shellcheck
	# over every run: block, so it needs shellcheck on PATH too.
	actionlint

lint-spell: ## Lint common misspellings (codespell)
	# Quoted spans and the words inside URLs are not spell-checked: a quotation
	# is never "corrected".
ifneq ($(strip $(CHANGED_FILES)),)
	$(CHANGED) spell --skip='$(SPELL_SKIP)' -- $(SPELL_FLAGS)
else
	$(UV) run codespell $(SPELL_FLAGS) --skip='$(SPELL_SKIP)'
endif

SPELL_FLAGS := --ignore-words=.codespellignore --ignore-regex='"[^"]*"' --uri-ignore-words-list='*'

# What codespell never reads: the byte-exact data homes, and generated or
# installed trees.
SPELL_SKIP := ./tests/golden,./tests/fixtures,./.git,*/node_modules,./.venv,./uv.lock,*/package-lock.json
SPELL_SKIP := $(SPELL_SKIP),./bazel-*,./MODULE.bazel.lock,./compile_commands.json
SPELL_SKIP := $(SPELL_SKIP),./build/doxygen,./third-party,./tools/bazel/registry


lint-cpp: ## Lint the Bazel files (buildifier)
ifneq ($(strip $(CHANGED_FILES)),)
	$(CHANGED) cpp
else
	$(BAZEL_FILES) | xargs -r buildifier -mode=check -lint=warn
endif

format: $(FORMAT) ## Rewrite files in place

format-check: $(FORMAT_CHECK) ## Assert formatting without rewriting

format-py: ## Rewrite Python files in place (ruff)
	$(UV) run ruff format --force-exclude .

format-check-py: ## Assert Python formatting (ruff)
	$(UV) run ruff format --check --force-exclude .

# A notebook is committed without outputs, execution counts or run metadata;
# ruff formats and lints its cells with the Python files.
format-notebooks: ## Strip outputs and run metadata from every notebook
	$(UV) run python -m tools.notebooks.outputs

format-check-notebooks: ## Assert no notebook carries outputs or run metadata
	$(UV) run python -m tools.notebooks.outputs --check

format-cpp: ## Rewrite the C++ and Bazel files in place (clang-format, buildifier)
	$(CPP_FILES) | xargs -r $(CLANG_FORMAT) -i
	$(BAZEL_FILES) | xargs -r buildifier -mode=fix

format-check-cpp: ## Assert the C++ and Bazel files' formatting (clang-format, buildifier)
	$(CPP_FILES) | xargs -r $(CLANG_FORMAT) --dry-run --Werror
	$(BAZEL_FILES) | xargs -r buildifier -mode=check

## --- types ---------------------------------------------------------------

typecheck: $(TYPECHECK) ## Type-check every language

typecheck-py: ## Type-check Python (mypy, strict)
	$(UV) run mypy $(wildcard python) tools

# The C++ analysis that needs the build graph, as the type checkers above do:
# it builds the packages to have a compile database to read. With
# CHANGED_FILES set (tools/ci/changed.py), only the translation units a changed
# file reaches are analyzed, a changed header's through the dependency files of
# the units that include it, and every unit when a global input such as
# .clang-tidy, the Bazel module or tools/cpp/ changed (tools/cpp/clang_tidy.py).
typecheck-cpp: ## Analyze the C++ sources under the C++ roots (clang-tidy; CHANGED_FILES: only what a change reaches)
	$(UV) run python -m tools.cpp.clang_tidy $(BAZEL_FLAGS)

# The headers' Doxygen comments, parsed by clang with the include paths Bazel's
# compile actions use, so it builds the packages as typecheck-cpp does; the
# findings tools/cpp/doc-comments-baseline.txt lists are accepted.
doc-check-cpp: ## Check the C++ headers' Doxygen comments (@brief, @param, @return)
	$(UV) run python -m tools.cpp.doc_comments $(BAZEL_FLAGS)

## --- tests ---------------------------------------------------------------

test: $(TESTS) ## Run every test

test-py: ## Run the Python suites (pytest)
	$(UV) run pytest

test-notebooks: ## Run every notebook top to bottom in a fresh kernel
	$(UV) run python -m tools.notebooks.execute

# With CHANGED_FILES set (tools/ci/changed.py), only the tests that reach a
# changed file run (tools/cpp/affected.py), and no Bazel runs when none does.
# Naming a test makes Bazel fail on one the host cannot run, where //... skips
# it, hence --skip_incompatible_explicit_targets.
test-cpp: ## Run every Bazel test (CHANGED_FILES: only the tests a change reaches)
ifneq ($(strip $(CHANGED_FILES)),)
	patterns="$$(python3 -m tools.cpp.affected --bazel "$(BAZEL)" $(BAZEL_FLAGS))" || exit 1; \
	if [ -n "$$patterns" ]; then $(BAZEL) test $(BAZEL_FLAGS) --skip_incompatible_explicit_targets $$patterns; \
	else echo "test-cpp: no changed file reaches a Bazel test"; fi
else
	$(BAZEL) test $(BAZEL_FLAGS) //...
endif

sanitize-cpp: ## Run the C++ suites under a sanitizer (SANITIZER=asan|ubsan|tsan)
	patterns="$$($(CPP_PATTERNS))"; \
	$(BAZEL) test --config=$(SANITIZER) $(BAZEL_FLAGS) $$patterns

# The AddressSanitizer run turns every bool_flag of tools/bazel/features/BUILD.bazel
# on, so the paths the flags switch are checked too; tools/quality/lint_contract_test.sh
# holds this line to that file. CUDA is no bool_flag there and stays off: it
# needs a CUDA toolkit, which most hosts lack. A caller's BAZEL_FLAGS is kept.
sanitize-cpp-asan: ## Run every suite under AddressSanitizer, with Qt5, OpenGL and cppoptlib on
	$(MAKE) --no-print-directory sanitize-cpp SANITIZER=asan BAZEL_FLAGS="$(BAZEL_FLAGS) --//tools/bazel/features:qt5=true --//tools/bazel/features:opengl=true --//tools/bazel/features:cppoptlib=true"

sanitize-cpp-ubsan: ## Run every suite under UndefinedBehaviorSanitizer
	$(MAKE) --no-print-directory sanitize-cpp SANITIZER=ubsan BAZEL_FLAGS="$(BAZEL_FLAGS)"

sanitize-cpp-tsan: ## Run every suite under ThreadSanitizer
	$(MAKE) --no-print-directory sanitize-cpp SANITIZER=tsan BAZEL_FLAGS="$(BAZEL_FLAGS)"

# The combined LCOV report, then each package against its floor in
# tools/cpp/coverage-floors.txt.
coverage-cpp: ## Measure the C++ line coverage and check it against the floors
	patterns="$$($(CPP_PATTERNS))"; \
	$(BAZEL) coverage --combined_report=lcov $(BAZEL_FLAGS) $$patterns
	$(UV) run python -m tools.cpp.coverage_check

# Optimized, since a timing of an unoptimized build measures the wrong thing,
# and one after another, since two at once measure each other.
bench-cpp: ## Run every C++ benchmark, optimized (Google Benchmark)
	universe="$$($(CPP_UNIVERSE))"; \
	for target in $$($(BAZEL) query $(BAZEL_FLAGS) "attr(tags, \"\\bbenchmark\\b\", $$universe)"); do \
		$(BAZEL) run -c opt $(BAZEL_FLAGS) "$$target"; \
	done

## --- build ---------------------------------------------------------------

build: $(BUILD) ## Build every deliverable

# A cloud session's proxy refuses the GitHub source archives google_benchmark
# and pybind11 download. This rebuilds each one from a git clone into Bazel's
# repository cache, only when it reproduces the recorded hash.
prefetch-cpp: ## Fetch the C++ dependencies, rebuilding refused GitHub archives from clones
	python3 -m tools.cpp.prefetch --bazel "$(BAZEL)" $(BAZEL_FLAGS)

build-cpp: ## Build every Bazel target, benchmarks included
	$(BAZEL) build $(BAZEL_FLAGS) //...

compile-commands: ## Write compile_commands.json for clangd, from Bazel's actions
	$(UV) run python -m tools.cpp.compile_commands $(BAZEL_FLAGS)

# The path lists that cannot read tools/cpp/roots.txt themselves: the CI
# workflows' filters, the labeler's and the scoped-CI areas'.
cpp-roots: ## Rewrite the C++ roots' path lists after editing tools/cpp/roots.txt
	python3 -m tools.cpp.roots --write

cpp-roots-check: ## Assert every C++ roots' path list matches tools/cpp/roots.txt
	python3 -m tools.cpp.roots --check

# Fails on a malformed comment and on a public declaration without one.
docs-cpp: ## Write the C++ API reference into build/doxygen/html (Doxygen)
	$(UV) run python -m tools.cpp.api_docs

# Every wheel project_pybind_wheel defines; `make build` builds them too.
wheel: ## Build the Python wheels of the C++ bindings
	universe="$$($(CPP_UNIVERSE))"; \
	$(BAZEL) build $(BAZEL_FLAGS) $$($(BAZEL) query $(BAZEL_FLAGS) "kind(\"^py_wheel rule\$$\", $$universe)")

# Copies each extension and its stub out of the build into build/bindings/
# and names that directory in the .venv (tools/bazel/python/bridge.py).
bindings-env: ## Make the C++ bindings importable from the uv environment
	$(UV) run python -m tools.bazel.python.bridge --bazel $(BAZEL) $(BAZEL_FLAGS)

# The Python suites, mypy and the notebooks always see the extensions the
# current C++ builds.
test-py typecheck-py test-notebooks: bindings-env

# The Bazel Python targets' own lock, which uv writes but Bazel reads.
bindings-lock: ## Re-lock tools/bazel/python/requirements.in after editing it
	$(UV) pip compile tools/bazel/python/requirements.in \
		-o tools/bazel/python/requirements_lock.txt --python-version $$(cat .python-version) \
		--generate-hashes --custom-compile-command "make bindings-lock" --quiet


# What a release of HEAD would ship, without releasing it: the files
# .github/workflows/release.yml attaches, stamped with VERSION (default:
# today's next free one).
release-files: ## Build what a release would ship into dist/release (VERSION=YYYY.MM.DD.N)
	rm -rf dist/release
	tools/release/build.sh "$${VERSION:-$$(python3 -m tools.release.version next)}" dist/release

## --- generated files and contracts ---------------------------------------

agents: ## Regenerate the adapters and the module-derived lists
	bash tools/agents/generate-claude-adapters.sh

agents-check: ## Assert the committed adapters reproduce, and the contracts hold
	bash tools/agents/tests/skills_contract_test.sh
	bash tools/agents/tests/openspec_skills_test.sh
	bash tools/agents/tests/openspec_schemas_test.sh
	bash tools/quality/lint_contract_test.sh

openspec: ## Run the pinned OpenSpec CLI (e.g. make openspec ARGS='list')
	$(OPENSPEC) $(ARGS)

openspec-validate: ## Strictly validate every spec and open change
	$(OPENSPEC) validate --all --strict

openspec-status: ## List the changes left unfinished, unverified or unarchived, on every branch
	$(UV) run python -m tools.planning.status report

task-format-check: ## Check every open change's tasks against the shared task format
	$(UV) run python -m tools.planning.task_format

workflow-check: ## Check the workflow registry names its default and valid settings
	$(UV) run python -m tools.planning.workflow check

preferences-check: ## Check the preference files name only keys and values a step declares
	$(UV) run python -m tools.planning.preferences check

models-check: ## Check the step-model registry gives every role a model
	$(UV) run python -m tools.agents.step_models check

project-check: ## Check the project overlay's keys, types and globs in .agents/project.toml
	$(UV) run python -m tools.agents.project_overlay check

adr-check: ## Check that every ADR has its own number, title and sections, is indexed, and stays in its repository's range
	$(UV) run python -m tools.agents.adr_index

architecture-check: ## Check every ARCHITECTURE.md for its title and sections
	$(UV) run python -m tools.agents.architecture_docs

skill-refs-check: ## Check that every make target, build label and path a skill or guide names exists
	$(UV) run python -m tools.agents.skill_refs

hollow-tests-check: ## Fail on a test that cannot fail, beyond the baseline that only shrinks
	python3 -m tools.quality.hollow_tests

# The repository's own checks, which .agents/project.toml names too.
.PHONY: py-test-exit-check license-check core-build
py-test-exit-check: ## Fail on a Bazel py_test whose main drops pytest's exit status
	python3 -m tools.quality.py_test_exit

license-check: ## Fail when a core target reaches non-permissive code (docs/LICENSES.md)
	python3 tools/license_check.py --bazel "$(BAZEL)"

core-build: ## Build and test the MIT core alone, without the contrib targets
	$(BAZEL) build --build_tag_filters=-contrib //libs/... //python/...
	$(BAZEL) test --build_tag_filters=-contrib --test_tag_filters=-contrib //libs/... //python/...

consent-check: ## Check that AGENTS.md states the commit, push and pull-request rules once, and nothing else copies them
	$(UV) run python -m tools.agents.consent_rules

proposals-check: ## Fail while a planning proposal is left under docs/planning/
	$(UV) run python -m tools.agents.planning_proposals

## --- CI labels -----------------------------------------------------------

# The labels a person applies rather than the labeler: the ones CI reads when a
# run starts (docs/development/ci.md), and any a module adds. A label has to
# exist before anyone can apply it; --force updates one that does, so running
# this again is safe.
ci-labels: ## Create or update the labels a person applies, such as ci:full (needs gh)
	gh label create 'ci:full' --force --color 0E8A16 \
		--description 'CI: run the full gate on a draft'
	gh label create 'ci:self-hosted' --force --color 5319E7 \
		--description 'CI: run on self-hosted runners only, never a paid one'
	gh label create 'ci:skip' --force --color B60205 \
		--description 'CI: skip the gate on this pull request'
	# Each area's ci:<area> label, from .github/ci-scopes.toml.
	python3 -m tools.ci.scope labels | while IFS=$$'\t' read -r name description; do \
		gh label create "$$name" --force --color 1D76DB --description "$$description"; \
	done
	# Keeps a pull request out of the release notes (.github/release.yml).
	gh label create 'ignore-for-release' --force --color EDEDED \
		--description 'Release: leave this pull request out of the notes'

# The area labels a branch's committed changes fall under, as the plan job reads
# them: tools/ci/scope.py areas, over what the branch changed against the merge
# base of BASE and HEAD (docs/development/ci-scopes.md).
BASE ?= origin/main

.PHONY: ci-areas
ci-areas: ## Print the ci:<area> labels the branch's changes fall under (BASE= to compare with another ref)
	@python3 -m tools.ci.scope areas --base '$(BASE)'

## --- the gate ------------------------------------------------------------

check: lint format-check typecheck test build ## The full local gate, as CI runs it

# One line per gate step, `<step> <leaf>...`, from the lists above: what a proof
# of a local run names, and what the gate compares. It runs nothing but make,
# so it answers before any toolchain is set up.
ci-steps: ## Print each CI gate step's leaf targets
	@printf '%s\n' 'agents agents-check'
	@printf '%s\n' '$(strip lint $(LINT))'
	@printf '%s\n' '$(strip format $(FORMAT_CHECK))'
	@printf '%s\n' '$(strip typecheck $(TYPECHECK))'
	@printf '%s\n' '$(strip test $(TESTS))'
	@printf '%s\n' '$(strip build $(BUILD))'

# The merge method for pull request PR: `merge` or `squash`, and why, and the
# absorb of a squash into this branch (tools/ci/merges.py).
.PHONY: merge-method
merge-method: ## Print how pull request PR= merges (merge or squash) and why
	@$(UV) run python -m tools.ci.merges method '$(PR)'

.PHONY: absorb-squash
absorb-squash: ## Record the squash of pull request PR= in this branch, merging its first parent first (refuses unless it is safe)
	@$(UV) run python -m tools.ci.merges absorb '$(PR)'

# After a merge of main into a branch: names each line the branch added that the
# merge commit at HEAD lost, and exits 1 (tools/ci/merges.py).
.PHONY: merge-guard
merge-guard: ## Check the merge commit at HEAD kept every line the branch added (exits 1 naming each lost line)
	@$(UV) run python -m tools.ci.merges guard

# These run tools/ci/evidence.py as a module, from the repository, so that it can
# import tools.ci.proof; see docs/development/ci.md for the order to follow.
.PHONY: ci-verify ci-record ci-covers
ci-verify: ## Verify the CI gate's checks, and the slow jobs the branch reaches, locally and record what passed (TARGETS= to choose)
	$(UV) run python -m tools.ci.evidence $(strip verify $(TARGETS))

ci-record: ## Commit the recorded proof for HEAD as an empty commit
	$(UV) run python -m tools.ci.evidence record

ci-covers: ## Say whether ci:skip is safe for HEAD from the recorded proof; exit 0 only when safe, non-zero otherwise
	$(UV) run python -m tools.ci.evidence covers

clean: ## Remove local caches and build output
	rm -rf .pytest_cache .ruff_cache .mypy_cache
	rm -f compile_commands.json
	rm -rf build/doxygen
	if command -v $(BAZEL) >/dev/null; then $(BAZEL) clean; fi
