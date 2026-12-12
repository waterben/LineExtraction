## 1. WP-001 Parse

Depends: none
Covers: Rows are parsed

- [ ] 1.1 Reject a row whose width disagrees with its header
  - Test: `python/lineextraction/tests/test_csv.py::test_row_width` -- fails today because the width is not checked
  - Change: `python/lineextraction/csv.py`
  - Validate: `uv run pytest python/lineextraction/tests/test_csv.py`

## 2. WP-002 Report

Depends: WP-001
Covers: Rows are reported

- [ ] 2.1 Name the row in the error
  - Test: `python/lineextraction/tests/test_csv.py::test_row_named` -- fails today because the error has no row
  - Change: `python/lineextraction/csv.py`
  - Validate: `uv run pytest python/lineextraction/tests/test_csv.py`
