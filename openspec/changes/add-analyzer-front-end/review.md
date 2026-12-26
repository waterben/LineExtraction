# Review

## 2026-12-26 -- fresh-context reviewer (task loop) -- 7c00a01.. -- WP-002 A person detects, tunes and inspects in a browser

- `fix` A control typed into and put back got no `change` and stayed marked as being edited, so no answer reached it: leaving it ends the mark and shows the value in use, with a test.
- `fix` The layer test and the one-value-at-a-time test raced the picture's fetch, which did not count as busy: it counts, the canvas names what it shows in `data-shown`, and the tests wait for exact texts at pixels that differ from their neighbors.
- `fix` The zoom test waited for the view to differ from `0.0` as Python writes it, which `0` always did: it compares with the attribute read before the wheel.
- `fix` No test covered a setting changed while a layer is shown, nor a failed detection: both added.
- `fix` `test-browser` named no `node` requirement although it runs `web-check`: `bazel node`.
- `fix` `test-browser` ran `playwright install --with-deps`, with `apt` and `sudo`, on every run: it installs only where Chromium cannot be launched, and `docs/development/ci.md` says so.
- `fix` Count assertions could pass on the count before: each expected count is asserted to differ from it.
- `fix` The Detect button's detection did not read as busy and showed no sign: the status turns busy and the button reads "Detecting...".
- `fix` A detection error stayed after a later success, a failed profile left the old one drawn, a failed detection said "0 lines", and close code 1009 read as a plain close: the error goes, the profile is cleared, the status says "Detection failed.", and the page says the image is too large and to reload.
- `fix` A wheel turn during a drag was undone by the next move, and the old detector's controls stayed usable while the new one was asked for: the drag pans by each step, and the parameter and preset controls are disabled until the answer.

## 2026-12-26 -- fresh-context reviewer (task loop) -- 87d884f.. -- WP-001 The server carries the requests

- `fix` The command opened the page URL, so the token was on a command line other users can read: it opens a mode-0600 redirect file in a private temporary directory, removed on exit.
- `fix` `wait()` joined the thread, so on Python 3.12 Ctrl+C made `stop()` return early: `wait()` and `stop()` wait on an event set when the server has ended, tested with a real SIGINT.
- `fix` `http://[::1]:PORT` was an own origin although nothing listens there: left out of the own origins, still taken as `Host`.
- `fix` No test asserted the close code an idle client gets on stop: 1001 is asserted, and the README calls it best effort.
- `fix` The port-in-use test passed without the command exiting: it requires `SystemExit` with code 2.
- `fix` `--allow-origin` took `https://*` and an empty port: both are refused.
