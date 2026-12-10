# WP-001: Parse

## Goal

Rows are parsed.

## Scope

The CSV reader.

## Out of scope

None.

## Prerequisites

None.

## Requirements covered

- Rows are parsed

## Constraints

None.

## Test-first specification

Each task's test fails first.

## Tasks

### 1.1 Reject a row whose width disagrees with its header

- Test: `python/lineextraction/tests/test_csv.py::test_row_width` -- fails today because the width is not checked
- Change: `python/lineextraction/csv.py`
- Validate: `uv run pytest python/lineextraction/tests/test_csv.py`

### 1.2 Name the row in the error

- Test: `python/lineextraction/tests/test_csv.py::test_row_named` -- fails today because the error has no row
- Change: `python/lineextraction/csv.py`
- Validate: `uv run pytest python/lineextraction/tests/test_csv.py`

## Acceptance criteria

- [ ] A malformed row is rejected with its row number.

## Definition of done

- [ ] `make check` passes.
