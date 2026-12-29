# Documentation

LineExtraction grew out of a doctoral thesis, B. Wassermann, *Fast Line Segment
Extraction for Line Features and 3D Reconstruction*,
[doi:10.15496/publikation-122368](https://doi.org/10.15496/publikation-122368). The
thesis explains the methods it covers in depth. These pages explain what the library
does today, and what was measured.

| You want to know | Read |
| --- | --- |
| How an algorithm works, and what it is good for | [Concepts](concepts/README.md) |
| How well or how fast something does | [Results](results/README.md) |
| What is new or different since the thesis | [Since the thesis](since-the-thesis.md) |
| How to call a library | The `README.md` of the library in [`libs/`](../libs/) |
| How to build and set up | [Bazel](BAZEL.md), [local setup](development/local-setup.md), [WSL](WSL.md) |
| How to work in Python and in notebooks | [Jupyter](JUPYTER.md), [Rerun](RERUN.md) |
| Where test images and ground truth come from | [Resources](../resources/README.md) |
| Why something was decided | [Decision records](adr/README.md) |
| How changes are checked and released | [CI](development/ci.md), [releases](development/release.md) |
| Under which licenses the parts are | [Licenses](LICENSES.md) |

## Adding to it

- **A new algorithm, or a new idea in one:** copy
  [`concepts/template.md`](concepts/template.md) to a page of its own.
- **A new measurement:** copy [`results/template.md`](results/template.md), and name
  the report in the `reports` of its concept.
- **A figure comes with its program:** the program that prints it is in the
  repository, and the page gives the command. A script that stayed on one machine
  does not count.
- **A result that changed:** measure again and update its report, with the new date.
- **Something behaves differently from the thesis:** add a line to
  [Since the thesis](since-the-thesis.md).

Then write the overviews and check the pages:

```bash
python3 -m tools.ci.targets run docs-pages
```

CI fails on a page without its fields or sections, on a link that leads nowhere, and on
a concept that has neither a report nor the reason why it was not measured. A library's
`README.md` says how to use it and links to the concept, so that an explanation
stands in one place.
