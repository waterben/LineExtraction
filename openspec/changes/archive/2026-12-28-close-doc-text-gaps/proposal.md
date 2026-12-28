# Proposal

## Why

The "Text" part of the documentation backlog lists seven places where the
repository says something wrong about itself, or says nothing: unmeasured
ratings, a wrong name for one detector, calls that do not exist, classes and a
Python package without a description, and new features without a notebook.

## What Changes

- `libs/lsd/README.md` loses its star ratings and performance table and links to
  the detector scores instead.
- `LsdFGioi` is named for what it is, the LSD of Grompone von Gioi,
  Jakubowicz, Morel and Randall, wherever the repository calls it "Fusion of
  Global and Local Information", PLSD or a probabilistic detector.
- The `libs/lfd/README.md` configuration example calls options that exist,
  `libs/edge/README.md` names the MIT license, and the main README no longer
  speaks of two build systems.
- `LineUncertainty`, `geometry/multiview.hpp`, `fit_line_segments`, `LsdEDTA`
  and `LsdLdES` are described in the README of their library.
- `LsdCC`, `LsdCP`, `LsdFBW`, `LsdEL` and `LsdEP` get a section with their
  parameters and an example.
- `python/lsfm/README.md` is new.
- A notebook each, or a section of one, for matching by the line graph, the
  coverage score, the test of lines against chance and the color gradient.
- `ColorSobelDerivative` gets a Python binding in `le_imgproc`, which the color
  gradient notebook needs.
- The seven items leave `docs/internal/backlog.md`.

## Question

Does every statement and example these seven items add or change hold against
the code? It does when the C++ examples compile and run, the Python examples
and notebooks run, and the repository's documentation checks pass.

## Impact

- Documentation: `README.md`, `libs/lsd/README.md`, `libs/lfd/README.md`,
  `libs/edge/README.md`, `libs/geometry/README.md`, `libs/lsd/python/README.md`,
  `libs/imgproc/python/README.md`, `python/lsfm/README.md` (new),
  `examples/README.md`, `docs/JUPYTER.md`, `docs/since-the-thesis.md`,
  `docs/internal/backlog.md`.
- Code: comments in `libs/lsd/include/lsd/lsd_fgioi.hpp`, the class docstring in
  `libs/lsd/python/src/lsd_contrib_binding.cpp`, descriptions in
  `examples/lsd/python/`, a new binding in `libs/imgproc/python/`.
- Notebooks: `examples/notebooks/`.
- Lister terms: PLSD, ColorSobelDerivative, LineUncertainty, fit_line_segments.

## Decisions

- One change and one pull request for all seven items, as the request asks for
  all of them; each work package is a commit of its own.
- A wrong name is corrected everywhere it appears, not only in the two files the
  backlog names.
- The color gradient notebook uses a binding of the C++ class rather than a
  NumPy rewrite, as the repository's "use the library first" rule says.
- `LsdEDTA` is documented as what it is: a wrapper for a library that is not
  part of the repository, so it has no example that could run here.
- Profile balanced: C++ and Python examples that have to hold against the code,
  and one new binding.
