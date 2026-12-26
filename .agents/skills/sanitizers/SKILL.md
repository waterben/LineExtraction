---
name: sanitizers
description: "Running the C++ suites under AddressSanitizer, UndefinedBehaviorSanitizer or ThreadSanitizer, and reading what they report. Use when: ASan, UBSan, TSan, address sanitizer, undefined behavior sanitizer, thread sanitizer, a memory leak, use-after-free, buffer overflow, signed overflow, a data race, make sanitize-cpp, checking a C++ change before pushing it, a sanitizer config in .bazelrc."
metadata:
  module: cpp
---

# Sanitizers

Compile-time instrumentation that turns a memory error, an undefined
operation or a data race into a failing test with a stack trace. The
configurations live in `.bazelrc`; `make sanitize-cpp` runs every C++ suite
under the C++ roots (`tools/cpp/roots.txt`) with one of them.

## Every package is sanitizer-clean, and CI is the net

The packages under the C++ roots are this repository's own and stay clean under
AddressSanitizer and UndefinedBehaviorSanitizer. A finding there is a defect
the change introduced or uncovered, not a known issue to wave through.

The sanitizers are not in `make check`, which the gate runs, and not in a pull
request's proof: `make ci-verify` never runs them, and no change runs them
before its push by default, because each is a full rebuild of every package.
CI runs both in `memory-checks.yml`, on a ready pull request and a push to
`main` that change the C++ code or its build, and in a full run:
`sanitizers.yml` on the full-run cron where the repository turned one on, by
hand, and on a pull request labeled `ci:full`. ThreadSanitizer runs only by
hand.
Run both before a push only for a cause -- a change to memory ownership,
lifetimes, raw buffers or threads that the tests reach, a crash a test cannot
explain, or a red CI run to fix -- the AddressSanitizer run with every
feature flag in `tools/bazel/features` on, so the paths they switch are
checked too:

```bash
make sanitize-cpp-asan   # every suite, AddressSanitizer, every feature flag on
make sanitize-cpp-ubsan  # every suite, UndefinedBehaviorSanitizer
```

The feature flags live in the `sanitize-cpp-asan` recipe in the Makefile, and
this skill and every other document name the targets rather than repeating
the flags. A new `bool_flag` in `tools/bazel/features/BUILD.bazel`
joins that recipe, and the lint contract fails until it has. Say in the
change's summary whether you ran them; when you did not, the pull request's
`Memory checks` look for a sanitizer finding.

## The configurations

| `SANITIZER=` | Detects | Runtime options (`--test_env`) |
| --- | --- | --- |
| `asan` | use-after-free, buffer overflow, double free, leaks | `ASAN_OPTIONS=detect_leaks=1:strict_string_checks=1` |
| `ubsan` | signed overflow, a bad shift, a null or misaligned access, an out-of-range conversion | `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`, compiled with `-fno-sanitize-recover=all` |
| `tsan` | data races, lock-order inversions | `TSAN_OPTIONS=halt_on_error=1:second_deadlock_stack=1` |

Each compiles with `-O1 -g` (AddressSanitizer adds
`-fno-omit-frame-pointer`), so a report names lines. Both compilers support
all three; MemorySanitizer is not configured, because it needs a standard
library built with it.

A target tagged `no-sanitizers` is neither built nor run under any of them:
a test that loads instrumented code into an uninstrumented process, such
as a Python test of an extension module, cannot work there. Tag only such a
target, and test the code it loads with a target the sanitizers do run.

**Never combine `asan` and `tsan`.** They instrument the same memory
operations with conflicting runtimes. `asan` with `ubsan` is fine, and so is
`tsan` with `ubsan`.

## Running them

```bash
make sanitize-cpp SANITIZER=asan                            # every suite, AddressSanitizer
make sanitize-cpp SANITIZER=ubsan
make sanitize-cpp SANITIZER=tsan                            # code that starts threads
make sanitize-cpp SANITIZER=asan BAZEL_FLAGS=--config=ubsan # both in one run
make sanitize-cpp SANITIZER=asan BAZEL_FLAGS=--config=clang # under clang instead of gcc
```

There is no `make` target for one test; Bazel names it directly:

```bash
bazel test --config=asan //<root>/<pkg>:test/<name>_test --test_output=streamed
```

## Reading a report

1. **Read the first report, top to bottom.** AddressSanitizer prints the bad
   access, then where the memory was allocated and where it was freed;
   ThreadSanitizer prints both racing accesses and the threads that made
   them; UndefinedBehaviorSanitizer prints the operation and its operands.
   Later reports are often consequences of the first.
2. **Find the frame in the repository's own code.** Frames in the standard library or in
   GoogleTest are where the defect surfaced, rather than where it is.
3. **Keep the reproduction.** If a test outside the suite found it, add that
   case to the package's tests before fixing, so `make sanitize-cpp` keeps
   catching it.
4. **Fix the cause, not the report.** No suppression file, no
   `__attribute__((no_sanitize(...)))`, no dropped option: none of those is
   configured here, and adding one to get a run green hides the defect
   instead of fixing it.

A leak reported at exit is a real leak: an owner that never released, and
`cpp-governance`'s ownership rules say what owns what. A leak report that
fails with "LeakSanitizer does not work under ptrace" means the test ran
under a debugger or a tracer, not that the code is wrong; run it without one.

## Cross-references

- **Building and the compiler selection:** `building`
- **Ownership, globals and threads:** `cpp-governance`
- **A finding you cannot place:** `systematic-debugging`
- **Where each check runs, and why the sanitizers run in CI rather than before a push:** `docs/development/ci.md`
