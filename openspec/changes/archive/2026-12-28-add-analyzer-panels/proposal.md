# Proposal

## Why

Three views can be used on their own, but what changes a session cannot, so a
workflow of one's own, such as the optimizer alone beside the quality surface,
still needs the full page.

## What Changes

- **Four panels:** the elements `<lsfm-table>`, `<lsfm-detector>`,
  `<lsfm-tools>` and `<lsfm-evaluation>`, and the notebook classes `LineTable`,
  `DetectorPanel`, `ToolPanel` and `EvaluationView`.
- **What an evaluation draws is shared** with the views of the lines, and the
  marks of a tool.
- **The tool panel shows what a tool shows**: tables, plots, pictures, and the
  runs of a tool that follows the selection.
- **An example web app and notebook** made of the parts.
- The full page draws its panels with the same code.

Non-goals:

- A panel for comparing detectors or searching parameters.

## Capabilities

### Modified Capabilities
- `analyzer-views`: panels, and an example of each host

## Impact

- `python/lsfm_analyzer/web/`: new `panels.ts`, `table.ts`, `evaluation.ts`,
  `detector.ts`, `tools.ts`; `viewer.ts`, `controls.ts`, `link.ts`,
  `parts.ts`, `elements.ts`, `results.ts`; `static/viewer.js`
- `python/lsfm_analyzer/`: `views.py`, `README.md`, tests
- `examples/web_app/`, `examples/notebooks/`, `examples/README.md`
- `docs/adr/0107-analyzer-views.md`
- No new dependency.
- Lister terms: `LineTable`, `ToolPanel`, `lsfm-tools`, `lsfm-evaluation`

## Decisions

- A panel takes no numbers of one's own, only the table does: the others change
  a session.
- A part asks its changes through the link, which sends them one after another
  and reads once after each.
- In a notebook what an evaluation draws is a value of the widget that `follow`
  links, as the mark of a cross-section is.

## Interfaces

- `<lsfm-table data>`, `<lsfm-detector>`, `<lsfm-tools tools="name, name">`,
  `<lsfm-evaluation>`.
- `lsfm_analyzer.views.LineTable(source, *, follow, height)`,
  `DetectorPanel(session, *, follow, height)`,
  `ToolPanel(session, *, tools, follow, height)`,
  `EvaluationView(session, *, follow, height)`.
