# Review

## 2026-12-26 -- fresh-context reviewer (task loop) -- 87d884f.. -- WP-001 The server carries the requests

- `fix` The command opened the page URL, so the token was on a command line other users can read: it opens a mode-0600 redirect file in a private temporary directory, removed on exit.
- `fix` `wait()` joined the thread, so on Python 3.12 Ctrl+C made `stop()` return early: `wait()` and `stop()` wait on an event set when the server has ended, tested with a real SIGINT.
- `fix` `http://[::1]:PORT` was an own origin although nothing listens there: left out of the own origins, still taken as `Host`.
- `fix` No test asserted the close code an idle client gets on stop: 1001 is asserted, and the README calls it best effort.
- `fix` The port-in-use test passed without the command exiting: it requires `SystemExit` with code 2.
- `fix` `--allow-origin` took `https://*` and an empty port: both are refused.
