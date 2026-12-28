# Tasks

## 1. WP-001 A host answers for a pair

Depends: none
Covers: A pair is reached by requests and followed

- [x] 1.1 Take a side in requests and add the requests of a pair
  - Test: `python/lsfm_analyzer/tests/test_protocol.py` -- fails today because `side` is an unknown field
  - Change: `python/lsfm_analyzer/protocol.py`, `python/lsfm_analyzer/tests/test_protocol.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`
- [x] 1.2 Serve a pair and its page, and tell of its changes
  - Test: `python/lsfm_analyzer/tests/test_server.py` -- fails today because the server takes no pair
  - Change: `python/lsfm_analyzer/server.py`, `python/lsfm_analyzer/widget.py`, `python/lsfm_analyzer/tests/test_server.py`
  - Validate: `bazel test //python/lsfm_analyzer:all`

## 2. WP-002 A person matches two pictures and sees their 3D lines

Depends: WP-001
Covers: A pair is shown and edited in a browser; The views of a pair work in a notebook

- [x] 2.1 Show the matched lines and the 3D lines on a page
  - Test: `python/lsfm_analyzer/tests/test_browser.py` -- fails today because there is no `/pair` page
  - Change: `python/lsfm_analyzer/web/`, `python/lsfm_analyzer/static/`, `python/lsfm_analyzer/BUILD.bazel`, `python/lsfm_analyzer/tests/test_browser.py`, `python/lsfm_analyzer/tests/test_wheel.py`
  - Validate: `python3 -m tools.ci.targets run test-browser`
- [x] 2.2 Show them in a notebook and document the views
  - Test: `python/lsfm_analyzer/tests/test_views.py` -- fails today because there is no `MatchesView`
  - Change: `python/lsfm_analyzer/views.py`, `python/lsfm_analyzer/tests/test_views.py`, `python/lsfm_analyzer/README.md`, `docs/adr/0110-analyzer-pair-page.md`, `docs/adr/README.md`, `docs/since-the-thesis.md`, `docs/concepts/stereo-lines.md`, `docs/results/stereo-lines.md`
  - Validate: `bazel test //python/lsfm_analyzer:all`
