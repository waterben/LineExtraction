# ADR 0105: The analyzer's page is bundled by a pinned esbuild

Status: Accepted
Date: 2026-12-28

## Context

[ADR 0101](0101-analyzer-front-end.md) has the front end as one TypeScript file
that `tsc` alone compiles to the committed `static/viewer.js`. The file has
grown with every tool, and its parts are to be usable on their own, so its
source is to be split into modules. The server serves one script and the widget
loads one module, and `tsc` writes a file for each source and bundles nothing.

Options considered:

- **Modules the browser loads one by one.** The server would serve a tree of
  files, and the widget, which hands the notebook one module, could not load
  them.
- **A bundler installed through npm.** Making the script would need Node and
  further packages.
- **The esbuild program, fetched by Bazel.** One file per platform, pinned by
  checksum, for a repository that already builds with Bazel.
- **Bundling while packaging, with nothing committed.** A run of the server
  from a checkout would need a build first.

## Decision

`//python/lsfm_analyzer:viewer_bundle` makes `static/viewer.js` of
`python/lsfm_analyzer/web/viewer.ts` and what it imports, with the esbuild
program `MODULE.bazel` pins by version and checksum. The script stays committed,
is not minified, and `web-check` fails where it differs from the build, as
[the viewer spec](../../openspec/specs/analyzer-viewer/spec.md) requires.

`tsc` checks the types and writes nothing.

This replaces what ADR 0101 says about compiling the front end. Its transport,
its hosts and its wheel stand.

## Consequences

- Building the wheel and running the server still need neither Node nor the
  bundler. A change of the front end needs Bazel to make the script and Node
  for the type check, and commits source and script.
- The source may be split into modules without changing what the server serves
  or the widget loads.
- esbuild removes types without checking them, so a type error reaches the
  script unless `web-check` runs.
- The program is pinned for Linux and macOS. On another system the script
  cannot be made.
