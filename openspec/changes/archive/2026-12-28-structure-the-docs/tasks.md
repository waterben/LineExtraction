# Tasks

## 1. WP-001 Check the concept and result pages

Depends: none

- [x] 1.1 A page that misses a field, a section, a report or a link target is reported, and the overviews are generated
  - Test: `tools/quality/tests/test_docs_pages.py::test_a_concept_needs_a_report_or_a_reason` -- fails today because there is no such check
  - Change: `tools/quality/docs_pages.py`, `tools/quality/tests/test_docs_pages.py`
  - Validate: `uv run pytest tools/quality/tests/test_docs_pages.py`
  - Outcome: 26 cases pass, run with `python3 -m pytest` since the session has no synced environment; `ruff check`, `ruff format --check` and `mypy --strict` pass on both files with the pinned versions through `uvx`. The cases assert each finding on a small tree of their own.

## 2. WP-002 Move the reports into the structure

Depends: WP-001

- [x] 2.1 The three reports stand under `docs/results/` with the front matter the check wants, and every link to them leads there
  - Test: `tools/quality/tests/test_docs_pages.py::test_the_repository_pages_pass` -- fails today because the folders do not exist
  - Change: `docs/results/README.md`, `docs/results/template.md`, `docs/results/detector-scores.md`, `docs/results/line-graph.md`, `docs/results/line-descriptors.md`, `evaluation/python/results.md`, `evaluation/python/reports/line_graph_report.md`, `evaluation/python/reports/lbd_benchmark_report.md`, `evaluation/README.md`, `evaluation/python/README.md`, `evaluation/python/tools/LBD_BENCHMARK.md`, `apps/line_analyzer/README.md`, `libs/lsd/README.md`, `libs/lfd/README.md`, `docs/internal/backlog.md`, `tools/quality/tests/test_docs_pages.py`
  - Validate: `uv run pytest tools/quality/tests/test_docs_pages.py`
  - Outcome: 27 cases pass. No figure in the reports changed; two sentences on the band sweep contradicted its table and are corrected; the account of a fixed crash of `LsdCP`, which is no result, is gone from the detector scores, and the commands stand under one heading.
- [x] 2.2 A reader finds each measured idea explained, what differs from the thesis, and where to add a new one
  - Test: `tools/quality/tests/test_docs_pages.py::test_the_repository_pages_pass` -- fails today because the folders do not exist
  - Change: `docs/README.md`, `docs/since-the-thesis.md`, `docs/concepts/README.md`, `docs/concepts/template.md`, `docs/concepts/line-detectors.md`, `docs/concepts/detector-presets.md`, `docs/concepts/line-graph.md`, `docs/concepts/line-descriptors.md`, `docs/results/README.md`, `README.md`, `libs/lsd/README.md`, `libs/lfd/README.md`, `libs/algorithm/README.md`
  - Validate: `uv run pytest tools/quality/tests/test_docs_pages.py`
  - Outcome: 27 cases pass, and `codespell` finds nothing in the changed documents.
- [x] 2.3 The gate fails on a page that breaks the structure, and the agent guide asks for the pages
  - Test: none -- the wiring is configuration; the gate's runner stops on a target without a mapping, shown by removing the `docs-pages-check` command
  - Change: `.agents/project.toml`, `.github/ci.toml`, `.github/ci-scopes.toml`, `docs/development/ci-scopes.md`, `AGENTS.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check project-check`, `uv run pytest tools/ci/tests`
  - Outcome: `docs-pages-check` and `project-check` pass, and the suites of `tools/ci`, `tools/agents` and `tools/quality` pass (918 passed, 4 skipped). The planned perturbation showed that `test_scope.py` does not notice a missing mapping: with the `docs-pages-check` line removed, its 288 cases and those of `test_targets.py` still pass. The gate's own runner notices it: `python3 -m tools.ci.targets run docs-pages-check` stops with exit 2 and "maps no docs-pages-check".
