---
name: security-audit
description: "Use when auditing this repository for security vulnerabilities. Triggers on: 'security audit', 'security review', 'how could this get hacked', 'is this upload or parser safe', 'find security bugs', 'pentest the API', 'SSRF review', 'is auth safe', 'can someone read another user's data', 'are there secrets in the repo', 'are our dependencies vulnerable', 'is the CI workflow safe'. Covers the surfaces most repositories share -- untrusted input parsing, subprocess and shell calls, deserialization and path traversal, outbound requests, authentication and data isolation, secrets in the tree and its history, dependency CVEs in the committed lockfiles, and CI workflow permissions -- weighted by the repository's own surfaces list. Handles an internal, read-only audit of the worktree and, only with written authorization, black-box probing of a deployment the team owns. Reports severity-ranked findings with file:line evidence."
metadata:
  module: agents
---

# Security audit

Find the bugs before attackers do. Weight the audit by where this
repository's risk actually sits -- the surfaces listed below -- rather than
by a generic checklist read top to bottom.

Works for:

- **An internal defensive audit** -- you can read the worktree. Every bug here
  is free: no live traffic, no scope question. This is the default, and it is
  read-only: report, do not fix, unless the user separately asks.
- **A deployment you have written authorization to probe** -- the team's own
  dev or staging environment.

Say which automated security gates the repository runs -- secret scanning,
dependency review, a scanner in CI -- and what they cover. Do not write as
though a baseline ran when none did; scanners miss logic, isolation and
configuration bugs anyway.

Parts of the layout may not exist yet. Inspect the tree before grepping for a
path; a surface that has not been built is a note about sequencing, not a
finding.

## Surfaces in this repository

The surfaces come from `.agents/project.toml`'s `[[surfaces]]`, most valuable
first, each with its `why` and `paths`. Where the overlay names none, derive
them from the tree and `AGENTS.md`, using the typical entries below as the
list, and say in the report that you did. Name each surface with where it
lives and why it matters. Typical entries:

- **Untrusted input parsing** -- every file format, request body,
  command-line argument or message the program reads from outside, and the
  parser that reads it.
- **Subprocess and shell calls** -- every place the program runs another
  program, and what reaches its arguments.
- **Deserialization** -- every load of a serialized object, model or config
  that did not come from this repository's own build.
- **Outbound requests** -- every call to another service, and whether any part
  of its target, or the data it sends, is caller-influenced.
- **Authentication and data isolation** -- who may read or change what, and
  where that is enforced.
- **Secrets** -- where credentials are configured, and where they must never
  appear.
- **Dependencies** -- the committed lockfiles, and which dependencies sit on
  an untrusted-input path.
- **CI and automation** -- workflow permissions, triggers that run untrusted
  code, and the secrets a workflow can reach.

## First -- what mode are we in?

| Signal | Mode |
|---|---|
| You can read the source in the worktree | inside (source audit) |
| User says "our codebase", "audit the repo", "is X safe" | inside |
| Only a URL or host, no source | outside (black-box) |
| Source **and** a running deployment of the same commit | both -- most powerful |

**Before probing any running deployment you need authorization in writing.**
The team's own staging, or a maintainer's explicit go-ahead. Auditing your own
checkout needs none; touching a live host does. Without it, stay in inside
mode.

Repository rules that bound every part of this audit (`AGENTS.md`):

- **Never paste a credential value** into a finding, an issue, a commit, a
  log, or generated documentation. Name the variable, quote the file and line,
  never the secret itself.
- **Never paste real customer, personal or production data either.** A finding
  that quotes it has reproduced the leak it reports. Reproduce with synthetic
  fixtures, and keep real data out of the repository entirely.
- **Never edit a recorded fixture or golden to build a reproduction.** A
  security fixture is a *new* synthetic file, never a modified one.
- **A parser hardening is a behavior change.** Run the golden and fixture
  tests before and after; if hardening moves a golden, that re-baseline is its
  own deliberate change with the diff explained, not a side effect of the fix.

---

## INSIDE mode -- source audit, cheapest first

### 1. Untrusted input parsing -- audit this before anything else

Find every entry point first: where bytes from outside -- an upload, a file
path, a request body, a command-line argument, another tool's output -- reach
a parser.

```bash
grep -rInE 'open\(|read_text|read_bytes|json\.load|csv\.|ZipFile|tarfile|ElementTree|lxml|argparse|click|sys\.argv' python/ tools/
```
```bash
# Bytes from outside: arguments, streams, files, the environment
grep -rInE 'argv|std::cin|ifstream|fopen|fread|getenv|std::filesystem' $(python3 -m tools.cpp.roots)
# Copies and reinterpretations whose bounds the code computes itself
grep -rInE 'memcpy|memmove|strcpy|strcat|sprintf|reinterpret_cast' $(python3 -m tools.cpp.roots)
```

In C++ a parser's bound is also its memory safety: an index or a length read
from the input and used unchecked is an out-of-bounds read or write, not
only a wrong result. `make sanitize-cpp SANITIZER=asan` over a test that
feeds the parser a truncated or oversized input is the cheapest proof.

- **Size and count bounds.** An input with no maximum length, record count or
  decompressed size is a cheap denial of service. Bounds are explicit,
  enforced before the expensive step, and fail with a clear error rather than
  a timeout.
- **Archives.** A decompression bomb exhausts the worker; a zip-slip entry
  whose name escapes the extraction root writes attacker-chosen paths. Bound
  the *decompressed* size, and validate every entry stays under the target
  directory.
- **XML.** Entity expansion and external entities turn a document into a
  denial of service or a file read. Any XML parse of untrusted input that is
  not an explicitly hardened parser is a finding.
- **Delimited text.** A naive split instead of a real reader shifts every
  later column when a field contains the delimiter, a quote or a newline --
  corrupting results rather than failing. Assert the column count per row.
- **Formula injection on export.** A spreadsheet cell written out beginning
  with `=`, `+`, `-` or `@` executes when someone opens it. Sanitize on write.
- **Filename and content-type trust.** A client-supplied filename joined into
  a path is traversal; a client-set content type trusted for dispatch lets the
  attacker pick the parser. Derive the storage name yourself and decide the
  format from content.

### 2. Subprocess and shell calls

```bash
grep -rInE 'subprocess|Popen|os\.system|shell=True|os\.exec|shlex' python/ tools/
```
```bash
grep -rInE 'std::system|system\(|popen|exec[lv]p?e?\(|posix_spawn' $(python3 -m tools.cpp.roots)
```

- A shell string built from anything a caller influences is command
  injection. Pass an argument list, never a shell string.
- The executable path comes from configuration, not from a request, and is
  validated -- a caller-chosen executable is arbitrary execution.
- A temporary input file goes to a private directory under a name the program
  chose, and is removed afterward.

### 3. Deserialization and path traversal

```bash
# Unsafe deserialization
grep -rInE 'pickle|yaml\.load\(|eval\(|exec\(|marshal|joblib\.load|torch\.load' python/ tools/
# Path traversal on stored or served files
grep -rInE 'open\(|Path\(|os\.path\.join|shutil' python/ tools/ | grep -iE 'request|param|filename|user|arg'
```

For every hit, trace whether caller input reaches the argument. An identifier
or filename interpolated into a path, an unsafe YAML load, or a pickle of
anything a caller supplied, is each direct traversal or code execution. A
model or data file loaded from outside the repository's own build is
untrusted input too.

### 4. Outbound requests -- SSRF and exfiltration at once

- Is the target a fixed configuration value, or can any part of it -- host,
  path, a callback URL in the request -- be influenced by the caller? A
  caller-controlled fetch target is SSRF.
- Is redirect-following on? An allowlisted host that redirects to a
  link-local metadata address defeats a host allowlist. Block private,
  loopback and link-local ranges before connect, and re-check after each
  redirect.
- Is TLS verification ever disabled?
- Does the upstream response body flow back to the caller? That turns SSRF
  into internal port scanning and metadata exfiltration.
- Does the call send data off-premises that someone decided may leave? A path
  that ships user data to a third party with no explicit opt-in is a finding.

### 5. Authentication and data isolation

- Every route or command that changes state, costs money, or returns
  someone's data requires authentication; a health check may be open.
- CORS is an allowlist of the project's own origins. `*`, or a reflected
  `Origin` with credentials, on a credentialed or cost-bearing endpoint is a
  finding on its own.
- Every read filters by the authenticated principal, and identifiers are
  unguessable. A caller passing another user's id and getting their data back
  is usually the worst bug a multi-user system can have.
- A shared cache keyed only on the input can leak another user's data, or its
  existence through timing.
- No rate limit in front of an expensive or paid operation means one caller
  can exhaust it. Absence is a finding.

### 6. Secrets in the repository and history

```bash
grep -rInE '(SECRET|TOKEN|KEY|PASSWORD|PRIVATE_KEY)\s*[=:]\s*["'\'']?[A-Za-z0-9/+=_-]{16,}' \
  --exclude-dir=.git --exclude-dir=.venv --exclude-dir=node_modules .
git log -p --all -S 'BEGIN RSA PRIVATE KEY' -S 'PRIVATE KEY-----' | head -50
git ls-files | grep -E '(^|/)\.env'
```

A tracked `.env` with real values is a finding. A key in history stays there
after the file is deleted, so a hit in `git log` means rotation, not just
removal.

### 7. Dependency CVEs

Each committed lockfile is a resolution input; read every one. Weight the
dependencies on an untrusted-input path first -- parsers, decoders, HTTP
clients -- then the rest. Where no `Makefile` target wraps an audit tool,
name the command you ran in the report.

```bash
uv run pip-audit 2>/dev/null || echo "pip-audit unavailable -- read uv.lock and check advisories by hand"
```
No audit tool reads `MODULE.bazel.lock`. List the resolved modules with
`bazel mod graph`, and check each `bazel_dep` in `MODULE.bazel` against its
project's advisories by hand, saying in the report that you did. A
`dev_dependency` (`googletest`, `google_benchmark`) is linked only into tests
and benchmarks, never into a library or a program, so it ranks below a
runtime dependency. A module overridden in the local registry
`tools/bazel/registry/` carries a patch of its own; read the patch too.

### 8. CI workflow permissions

```bash
grep -rnE 'permissions:|pull_request_target|workflow_run|secrets\.|GITHUB_TOKEN|uses: .*@' .github/workflows/
```

- A workflow with no top-level `permissions:` gets the repository's default
  token scope; least privilege is declared, per job where it differs.
- `pull_request_target` or `workflow_run` that checks out and runs the pull
  request's code hands a fork the repository's secrets.
- An action pinned to a branch or a moving tag can change under you; pin to a
  full commit SHA where the workflow can reach secrets.
- An untrusted value -- a pull request title, a branch name -- interpolated
  into a `run:` script is shell injection.

### 9. Logic bugs -- read the happy path

Grep finds the patterned bugs; the rest come from reading the flow as a story
and asking "what if the attacker controls this input?" at each step:

- **Input to output**, end to end: where does an untrusted byte reach a
  parser, a path, a shell, or a native binary?
- **Request to response**: authentication, validation, the work, any cache,
  the read back. Where can a principal see something that is not theirs?
- **Failure messages.** Confirm no error shown to a caller renders an internal
  path, a host name, a credential, or another user's data.

---

## OUTSIDE mode -- authorized black-box probing

Only against a deployment you are authorized to test. Work cheapest-first and
stay in scope.

```bash
# Only against an in-scope host. Flag any internal service reachable from outside.
nmap -sS -sV -Pn -T3 -p 22,80,443,5432,6379,8000,8080 target.internal
# Paths that should not answer on a hardened deployment
for p in .git/config .env docs openapi.json metrics; do
  printf '%-16s %s\n' "$p" "$(curl -s -o /dev/null -w '%{http_code}' "https://target.internal/$p")"
done
# Is CORS an allowlist? A reflected Origin or * on a credentialed route is a finding.
curl -sI -X OPTIONS https://target.internal/ -H 'Origin: https://attacker.test' \
  | grep -i 'access-control'
```

- **An unauthenticated state-changing or cost-bearing route**, confirmed live,
  is Critical.
- **Another principal's data readable** without authentication or with the
  wrong token is a disclosure. Critical.
- **A database or cache port published** is full-data compromise if it carries
  default auth.
- **Cloud metadata** is reachable only if you have already found an SSRF --
  pointing that SSRF at it returns live credentials, which is Critical.
- Use only synthetic data in a probe.

---

## Verify every finding before you write it up

Every sentence in a report is a load-bearing claim. Two ways they go wrong: a
broken probe (stale cache, wrong host) that never proved the bug, or a fix that
landed between passes.

- Dump raw output verbatim before calling anything "missing" or "defended".
- Re-run each probe; for a live host, from two sources if possible.
- Tag each finding: **verified on the deployment** / **verified locally** /
  **code-inspected only** / **partially mitigated**.
- Rank by severity -- Critical, High, Medium, Low -- and give each finding its
  entry point, its root cause at `file:line`, a synthetic proof of concept and
  a proposed fix.
- On a second pass over ~10 findings expect roughly one retraction, one
  downgrade, and one new adjacent finding. Zero movement means you are not
  re-verifying hard enough.
- If a claim turns out wrong, retract it explicitly.

Run the repository's own gates on any reproduction you build, so a "finding" is
not a broken fixture:

```bash
make test
make check
```

For a structured second read of a specific change, use the `code-review`
skill.

---

## Reporting and remediation

**An internal finding on our own repository:** report it, then fix it through
the normal flow if the user asks, or file it. There is no embargo.

- To fix: work on a branch, keep the change focused (do not fold a dependency
  upgrade or a redesign into a security fix -- `AGENTS.md`), and update the
  affected tracked document under `docs/` in the same change when behavior
  changes. Run the golden and fixture tests: a parser hardening that moves one
  needs a deliberate re-baseline, not a quiet one. Validate with `make check`
  before committing, and **do not commit or push unless the user asks**.
- To file instead of fix: open an issue with `gh` or the session's own GitHub
  tools, describing the entry point, the root cause with `file:line`, a
  synthetic proof of concept, and the proposed fix -- **never a credential
  value and never real data**. Posting to a tracker is outward-facing;
  confirm before the first write of a session. A vulnerability in a public
  repository goes through its private security advisory channel, not a
  public issue.

**An authorized external engagement** (you were given scope on a deployment you
do not own): deliver the report privately to whoever authorized it. Keep raw
captures local, redact any personal data you incidentally observe, and never
publish before the owner has fixed and agreed to disclose.

---

## Anti-patterns

| Thought | Reality |
|---|---|
| "Probe the running stack first, read the code later" | Inside first. The source audit is free and deterministic. |
| "A scanner would have caught it" | Scanners miss CORS posture, data isolation, SSRF allowlisting, CI permissions and logic bugs. |
| "The probe returned empty, so the defense is missing" | Suspect your probe. Re-run with `-v` and raw output before claiming anything. |
| "It only leaks data, not credentials" | Data is often the asset. A confidentiality failure can be Critical in its own right. |
| "I'll paste the payload so the finding is concrete" | Never a credential value, never real data. Quote `file:line`, name the variable. |
| "I'll add a malformed case to an existing fixture" | Recorded fixtures are compared as they stand. Write a new synthetic one. |
| "No rate limiter hit me, let me rotate IPs" | You just crossed from testing to evasion. Stop. |
| "This host looks related, I'll probe it too" | Only what the written scope names. |
| "I'll fix it while I'm here" | Read-only unless the user asks. The deliverable is the report. |
| "I'll commit the fix, tests can pass in the next commit" | Gates green before commit. And only commit when asked. |

## Red flags -- stop and reassess

- You are rotating source IPs, proxies, or user agents.
- You are probing a host the written scope does not name.
- You are about to paste a secret value, or real data, into a finding, an
  issue, or a commit.
- You are about to edit a recorded fixture or golden.
- You are writing a finding without a reproduction in hand.
- You are about to commit or push without the user having asked.
