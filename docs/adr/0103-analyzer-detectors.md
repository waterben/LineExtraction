# ADR 0103: Contrib detectors reach the analyzer by entry points, never by import

Status: Accepted
Date: 2026-12-27

## Context

The analyzer is to offer the detectors of the Line Analyzer application. Some
of them wrap third-party code that is not MIT licensed: AGPL code among it, and
code for research use only. The core is MIT, and nothing untagged may depend on
`contrib` code. The session and the web server are MIT, run without
`lsfm-contrib`, and have to offer its detectors where it is there.

Options considered:

- **The analyzer imports the contrib modules where it can.** The MIT packages
  would name contrib code, and the license boundary would rest on an exception
  handler.
- **A contrib package of its own wraps the analyzer**, with its own server or
  start command. Every host would need a second form of it.
- **A session takes further detectors, and the web server finds the declared
  ones**, as it does [tools](0102-analyzer-tools.md).

## Decision

A session takes a further detector by a name and a factory that gives a
`le_lsd.LsdBase_f64`. The web server adds to every session the detectors that
installed packages declare as entry points of the group
`lsfm_analyzer.detectors`, each under its entry point's name. No MIT package
imports a contrib module, and no request adds a detector. A detector under a
built-in name is refused.

## Consequences

- Installing a package that declares detectors is the choice to use them: the
  server offers them without a further switch, and they run with the rights of
  the person who started it.
- A script or a notebook adds the detectors it wants with `add_detector`.
- A detector has the presets and the profile of its name, where there are such.
- A detector that reads something else than the gray image needs the session
  widened.
- The group's name and what an entry point gives are a contract with packages
  outside this repository.
