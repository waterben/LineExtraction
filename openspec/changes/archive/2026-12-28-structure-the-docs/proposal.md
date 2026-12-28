# Proposal

## Why

The library has grown well past the thesis it comes from: a line graph,
matching by it, tuned presets, a new coverage score, new matchers. What they do
is told in the package READMEs, and what they reach in four places under
`evaluation/`, in pull request texts, or nowhere. A reader cannot tell which
algorithms go beyond the thesis, nor where a figure stands, and an author has no
place to put a new one, so new results are left out.

## What Changes

- `docs/README.md` is the start page: where to find what, with the thesis cited
  by its DOI.
- `docs/concepts/` has one page per idea, `docs/results/` one report per
  question. Each folder has a `template.md` to copy, and a `README.md` whose
  overview table is generated from the front matter of the pages.
- `docs/since-the-thesis.md` lists what is new or behaves differently from the
  thesis and its release.
- `tools/quality/docs_pages.py` writes the overviews and checks the pages: known
  fields, required sections, paths and links that exist, and a report, or the
  reason why there is none, for every concept. The gate runs the check.
- The three reports that exist move from `evaluation/python/` to `docs/results/`,
  each with a concept page that names it. Their figures do not change.
- `AGENTS.md` says that a new algorithm, or a change that moves a result, comes
  with its concept page and its report.

Not part of it: pages for the other algorithms, the results that stand in pull
requests alone, new measurements, and the corrections of wrong text in the
package READMEs. Each of them is a later change that fills this structure.

## Question

Can one check keep the concept pages, the reports and their overviews in step,
so that adding an idea or a result means copying one template? It is answered
when the existing reports stand in the structure, the overviews are generated,
and the check fails on a concept without a report or a reason.

## Impact

- New: `docs/README.md`, `docs/since-the-thesis.md`, `docs/concepts/`,
  `docs/results/`, `tools/quality/docs_pages.py` and its tests.
- The gate: `.agents/project.toml` (`docs-pages`, `docs-pages-check`),
  `.github/ci.toml`, `.github/ci-scopes.toml`.
- Lister terms: `adr-check`, `results.md`, `line_graph_report`,
  `lbd_benchmark_report`, `recon_benchmark`
- Made stale: `README.md`, `AGENTS.md`, `docs/development/ci-scopes.md`,
  `apps/line_analyzer/README.md`, `evaluation/README.md`,
  `evaluation/python/README.md`, `evaluation/python/tools/LBD_BENCHMARK.md`,
  `libs/lsd/README.md`, `libs/lfd/README.md`, `docs/internal/backlog.md`.
- Staying accurate: `docs/development/ci.md`, `docs/development/agent-tooling.md`,
  `docs/development/local-setup.md`, `docs/adr/README.md` and the skills, which
  name the gate's files and `adr-check` but list no gate step this adds to.

## Decisions

- Front matter in YAML carries the facts of a page, since GitHub shows it as a
  table and the overview can be generated from it.
- The check is its own module beside the other document checks, on PyYAML, which
  the project already depends on.
- A concept without a report must say why in `not_measured`, so a missing
  evaluation shows in the overview instead of staying unseen.
- The reports keep their text; only front matter, links and the account of a
  fixed crash, which is no result, change.
- Profile balanced: a new check in the gate and documents across several
  packages.
