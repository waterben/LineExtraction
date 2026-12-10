# C++ governance rationale

The reasoning behind each rule in [the governance skill](../SKILL.md), and
how to move code onto it.

## Memory and ownership

### Raw `new` / `delete` → smart pointers and containers

**Why:** manual memory management is where leaks, double frees and
use-after-free come from. RAII releases the resource on every path out of a
scope, an exception included, and makes the owner visible in the type.

```cpp
// BEFORE
Widget* widget = new Widget(42);
use(*widget);
delete widget;  // skipped when use() throws

// AFTER
auto widget = std::make_unique<Widget>(42);
use(*widget);   // released on every path
```

Default to `std::unique_ptr`. Reach for `std::shared_ptr` only when several
owners genuinely share one lifetime; a `shared_ptr` used for convenience
hides who is responsible for the object. A non-owning view is a reference,
a `std::span` or a `std::string_view` -- never a pointer that might or might
not own.

### Pointer arithmetic → `std::span`

`argv + 1` and `buffer[i]` on a raw pointer carry no bound. `std::span`
keeps the size with the pointer, so a loop over it cannot run off the end,
and `cppcoreguidelines-pro-bounds-pointer-arithmetic` stops flagging the
code because there is no arithmetic left to flag.

## Includes

### By package path, never relative

`project_cc_library` sets `strip_include_prefix = "include"`, so
`"<pkg>/greet.hpp"` resolves the same from the package's own sources, its
tests and every consumer. A relative include (`"../include/<pkg>/greet.hpp"`)
reaches the file without going through the target that owns it. Bazel checks
every header a compile action reads against the headers its target's
dependencies declare and fails with "undeclared inclusion" when they
disagree, so a relative include either breaks the build or, worse, works
until the file moves.

### Include what you use

A header that compiles only because its includer happened to include
`<string>` first breaks the day the includer changes. Every header includes
its own dependencies; `misc-include-cleaner` is not enabled, so this is held
in review.

## Language features

### C-style casts → named casts

A C-style cast silently picks whichever of `static_cast`, `const_cast` and
`reinterpret_cast` makes the expression compile, including the dangerous
ones. A named cast states the intent and can be searched for.

| Cast | When |
| --- | --- |
| `static_cast<T>` | A well-defined conversion: a number to another, an enum to its value |
| `const_cast<T>` | A C API that takes a non-const pointer it does not write through; say so |
| `reinterpret_cast<T>` | Reading bytes as a type; a comment and a named `NOLINTNEXTLINE` |
| `dynamic_cast<T>` | Rarely; a closed set of types is a `std::variant` instead |

`static_cast<unsigned char>(c)` before `std::iscntrl` in the example is the
cast that keeps a negative `char` from being undefined behavior.

### `std::bind` → lambdas

A lambda is easier to read, gives better error messages, and inlines.

```cpp
// BEFORE
auto handler = std::bind(&Server::handle, this, std::placeholders::_1, 42);

// AFTER
auto handler = [this](const Request& request) { return handle(request, 42); };
```

### Macros → `constexpr` and functions

A macro has no type, no scope and no namespace: `#define MAX 256` replaces
every `MAX` token in every file that includes it. `constexpr int kMax = 256;`
is typed, scoped and visible to the debugger. The one macro use left is a
build-time switch a feature flag sets through `defines`, which only the
preprocessor can test.

### `using namespace`

A using-directive in a header leaks into every file that includes it; in a
`.cpp` it still makes a later name collision between `std::` and a
dependency into a confusing compile error. `google-build-using-namespace`
flags both, so the rule has no exception. A namespace alias
(`namespace fs = std::filesystem;`) gives the brevity without the leak.

## Naming

Types in `CamelCase` and everything else in `snake_case` lets a reader tell
a type from a value at a glance while reading like the standard library:
`names.push_back(...)` and `greet(...)` look the same. Constants and
enumerators take the `k` prefix of Google's style guide, which the
formatting is based on and the example's `kWhitespace` follows. A trailing `_` on a private
member keeps a parameter from shadowing it:

```cpp
void set_name(std::string name) { name_ = std::move(name); }
```

If a package already follows another convention consistently, follow it
there rather than mixing two in one file, and say so in the package's
`README.md`.

## Global state and static initialization

1. **Initialization order across translation units is unspecified.** A
   global in `a.cpp` whose constructor reads a global in `b.cpp` may read
   it before it is constructed.
2. **A global's constructor runs before `main()`.** If it throws, the
   program terminates with no handler to report it (`cert-err58-cpp`).
3. **A mutable global is shared state every test sees**, so tests stop being
   independent of their order.

```cpp
// WRONG -- may run before g_registry is constructed
// registry.cpp
Registry g_registry;
// plugin.cpp
const bool g_registered = g_registry.add("plugin");

// RIGHT -- constructed on first use
Registry& registry() {
  static Registry instance;
  return instance;
}

// BEST -- the dependency passed in
class Processor {
 public:
  explicit Processor(const Config& config) : config_(config) {}

 private:
  const Config& config_;
};
```

A shared library adds a fourth hazard: each library loaded into a process
can carry its own copy of a global, so a "singleton" is one per library. No
macro here builds a shared library today, so this applies only once one is
introduced, and then a global meant to be shared needs a test that loads the
library and proves it.

## Suppressions

A `NOLINT` is a claim that the check is wrong here. Naming the check limits
the claim to that one check, and the reason on the line above lets a
reviewer judge it. A bare `NOLINT`, or a check switched off in `.clang-tidy`
without its reason, is a finding left unread rather than a finding answered.
