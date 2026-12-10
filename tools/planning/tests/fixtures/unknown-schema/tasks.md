## 1. Parse

- [ ] 1.1 Reject a row whose width disagrees with its header
  - Test: `python/lineextraction/tests/test_csv.py::test_row_width` -- fails today because the width is not checked
  - Change: `python/lineextraction/csv.py`
  - Validate: `uv run pytest python/lineextraction/tests/test_csv.py`
