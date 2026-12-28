# Tasks

## 1. WP-001 Check the concept and result pages

Depends: none

- [ ] 1.1 A page that misses a field, a section, a report or a link target is reported, and the overviews are generated
  - Test: `tools/quality/tests/test_docs_pages.py::test_a_concept_needs_a_report_or_a_reason` -- fails today because there is no such check
  - Change: `tools/quality/docs_pages.py`, `tools/quality/tests/test_docs_pages.py`
  - Validate: `uv run pytest tools/quality/tests/test_docs_pages.py`

## 2. WP-002 Move the reports into the structure

Depends: WP-001

- [ ] 2.1 The three reports stand under `docs/results/` with the front matter the check wants, and every link to them leads there
  - Test: `tools/quality/tests/test_docs_pages.py::test_the_repository_pages_pass` -- fails today because the folders do not exist
  - Change: `docs/results/README.md`, `docs/results/template.md`, `docs/results/detector-scores.md`, `docs/results/line-graph.md`, `docs/results/line-descriptors.md`, `evaluation/python/results.md`, `evaluation/python/reports/line_graph_report.md`, `evaluation/python/reports/lbd_benchmark_report.md`, `evaluation/README.md`, `evaluation/python/README.md`, `evaluation/python/tools/LBD_BENCHMARK.md`, `apps/line_analyzer/README.md`, `libs/lsd/README.md`, `libs/lfd/README.md`, `docs/internal/backlog.md`
  - Validate: `uv run pytest tools/quality/tests/test_docs_pages.py`
- [ ] 2.2 A reader finds each measured idea explained, what differs from the thesis, and where to add a new one
  - Test: `tools/quality/tests/test_docs_pages.py::test_the_repository_pages_pass` -- fails today because the folders do not exist
  - Change: `docs/README.md`, `docs/since-the-thesis.md`, `docs/concepts/README.md`, `docs/concepts/template.md`, `docs/concepts/line-detectors.md`, `docs/concepts/detector-presets.md`, `docs/concepts/line-graph.md`, `docs/concepts/line-descriptors.md`, `docs/results/README.md`, `README.md`
  - Validate: `uv run pytest tools/quality/tests/test_docs_pages.py`
- [ ] 2.3 The gate fails on a page that breaks the structure, and the agent guide asks for the pages
  - Test: `tools/ci/tests/test_scope.py` -- will pass on arrival, since it holds every step's targets to a mapping; removing the `docs-pages-check` command makes it fail
  - Change: `.agents/project.toml`, `.github/ci.toml`, `.github/ci-scopes.toml`, `docs/development/ci-scopes.md`, `AGENTS.md`
  - Validate: `python3 -m tools.ci.targets run docs-pages-check project-check`, `uv run pytest tools/ci/tests`
