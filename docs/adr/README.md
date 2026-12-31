# Architecture decision records

One file per decision that still constrains work after the change that made
it has merged: why it was taken, what was decided, and what follows from it.
A decision that ends with its change is a line in that change's proposal or
pull request description, not an ADR.

- Name a new ADR `NNNN-<slug>.md`, a four-digit number and a kebab-case
  slug, copied from [template.md](template.md). The template and a
  generated repository number their records in separate ranges: in the template, take
  the next free number below 0100; in a generated repository, take the next
  free number from 0100, so its first record of its own is 0100.
- Give it the sections Context, Decision and Consequences, in that order.
- List it below. `make adr-check` reports an ADR missing from this list or
  missing a section, two ADRs sharing a number, a title naming another
  number than its file or not in the `# ADR NNNN:` form, and a record
  outside its repository's range, and a record whose `Status:` line and index row state different
  statuses -- another leading word, or another set of records after
  `extended by` or `superseded by`.
  The template's records number from 0001 to 0099 and a project's from 0100,
  no number names two records, and the answers file's `template_adrs` lists
  the template records a repository received, which `make adr-check` holds
  it to.
- Never edit an accepted ADR's decision; supersede it with a new ADR and
  mark the old one's status as superseded, linking the new one. A later
  ADR that only widens an earlier one, rather than overriding it, is
  recorded the same way: the earlier record's status becomes
  `Accepted; extended by <the new ADR>` and its decision text stays as it
  was.
  A later ADR that overrides only part of an earlier one leaves the rest
  of it standing, and the earlier record's status becomes
  `Accepted; superseded in part by <the new ADR>`.

| ADR | Decision | Status |
| --- | --- | --- |
| [0100](0100-analyzer-request-interface.md) | Every front end of the analyzer talks to it in headers and buffers | Accepted; extended by ADR 0104 and ADR 0109 |
| [0101](0101-analyzer-front-end.md) | The analyzer's front end is one script in a wheel of its own, with two hosts | Accepted; superseded in part by [ADR 0105](0105-analyzer-front-end-bundle.md) |
| [0102](0102-analyzer-tools.md) | A tool of the analyzer returns data and never draws | Accepted; extended by ADR 0106 |
| [0103](0103-analyzer-detectors.md) | Contrib detectors reach the analyzer by entry points, never by import | Accepted |
| [0104](0104-analyzer-live-view.md) | The analyzer's front ends follow a session that reports its changes | Accepted |
| [0105](0105-analyzer-front-end-bundle.md) | The analyzer's page is bundled by a pinned esbuild | Accepted |
| [0106](0106-analyzer-tool-results.md) | A tool of the analyzer shows results as data of fixed kinds | Accepted |
| [0107](0107-analyzer-views.md) | The analyzer's parts are elements that share one link to a session | Accepted |
| [0108](0108-analyzer-stereo-pair.md) | A pair of pictures is two sessions of the analyzer and what lies between them | Accepted |
| [0109](0109-analyzer-jobs.md) | Long work of the analyzer runs as a job that front ends poll | Accepted |
| [0110](0110-analyzer-pair-page.md) | The page reaches a pair through the session's connection, a side per request | Accepted |
| [0111](0111-link-edge-pixels-in-parallel.md) | A line detector on the GPU links edge pixels by local rules | Accepted |
