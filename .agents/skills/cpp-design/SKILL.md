---
name: cpp-design
description: "C++17 design patterns and architecture guidance for the repository's C++ packages, under the C++ roots in tools/cpp/roots.txt. Use when: C++ API design, refactoring C++ code, architecture review of a C++ package, reducing a library's public surface, C++ code smells, value semantics, composition over inheritance, concepts, CRTP, type erasure, std::variant and visitors, strong types, splitting a package."
paths: ["**/*.cpp", "**/*.hpp", "**/*.cc", "**/*.h"]
metadata:
  module: cpp
---

# C++ design patterns & architecture

Design guidance for the C++17 packages under the C++ roots
(`tools/cpp/roots.txt`, `libs/` here). The pattern sketches use C++20; write
their C++17 form here (SFINAE or a `static_assert` for a concept, a
pointer and a size for `std::span`, a hand-written comparison for `<=>`). The banned-API,
naming and formatting rules live in `cpp-governance`, and the package layout
in `bazel-patterns`; this skill is about shape.

## When to use

- Reviewing or refactoring a C++ API
- Architecture review of a C++ package
- Choosing between design patterns
- Reducing the public surface of a library

## Design principles

1. **Value semantics** -- a type that can be copied or moved like an `int`
   is easier to reason about than one shared through pointers. Reach for
   reference or pointer semantics only for polymorphism or a genuinely shared
   lifetime.
2. **Composition over inheritance** -- compose small orthogonal types rather
   than deepen a class hierarchy.
3. **RAII** -- every resource has an owner whose destructor releases it.
4. **`const` by default** -- mutable only where it must be.
5. **Minimal public surface** -- `include/<pkg>/` holds what consumers
   need, and nothing else. Everything a header exposes is something a
   consumer can come to depend on.
6. **Plain functions first** -- a free function over values, like the
   example's `greet()`, is the easiest thing to test and to reuse. A class
   earns its place by holding an invariant.

## The package is the unit of design

A package is a Bazel target with a visibility, so its
boundary is enforced, not conventional:

- **Public headers are the API.** A type used only by the package's own
  sources lives under `src/`, which a consumer cannot include.
- **Narrow visibility is a design statement.** A library visible to the two
  packages that use it says who those are; `//visibility:public` says
  nothing.
- **Split a package when its parts change for different reasons**, not when
  it gets long. Two packages with a dependency between them are cheaper
  than a cycle, which Bazel refuses outright.
- **Dependencies point one way.** A lower-level package never includes a
  header of one that depends on it; `bazel query` shows the graph:
  `bazel query 'deps(//<root>/<pkg>)'`.

## Pattern catalog

See [code sketches for each pattern](../../../.agents/skills/cpp-design/references/patterns.md).

| Pattern | When to apply |
| --- | --- |
| **Concepts** | Constrain a template so a wrong argument fails at the call, with a readable message |
| **Strong types** | A domain quantity (`Meters`, `UserId`) that must not be mixed with another of the same representation |
| **`std::variant` + visitor** | An operation over a closed set of types, with the compiler checking every case |
| **Type erasure** | One interface over unrelated types, without making them inherit from anything |
| **Strategy** | An algorithm chosen at run time, passed as a function object |
| **CRTP mixin** | Shared behavior added to several types without virtual dispatch |
| **Policy-based design** | N near-identical classes collapsed into one template parameterized by behavior |

Prefer the top of the table: a concept or a strong type costs nothing to
read, and CRTP or policies are for when a measurement says dispatch matters.

## Smell catalog

| Smell | Symptom | Suggestion |
| --- | --- | --- |
| **God class** | One class with many unrelated responsibilities | Split along the responsibilities |
| **Leaky abstraction** | Implementation types or third-party headers in `include/<pkg>/` | Move them to `src/`; forward-declare, or use type erasure or a pimpl |
| **Primitive obsession** | `int`, `double`, `std::string` for distinct domain concepts | A strong type per concept |
| **Out parameters** | `bool parse(std::string_view, Result& out)` | Return the value: `Result`, `std::optional<Result>`, or throw |
| **Feature envy** | A function that reads another type's data more than its own | Move it to the data's owner |
| **Speculative generality** | A template or interface with one instantiation | Remove it until a second use exists |
| **Copy-paste variation** | Several classes differing by a type or a constant | One template, or one function with a parameter |
| **Header coupling** | A header that includes far more than its declarations need | Include what is used; forward-declare what is only referenced |

## API rules

- **One header, one concept.** A consumer includes what it uses and no more.
- **Take views, return values.** Parameters that only read are
  `std::string_view` or `std::span<const T>`; results are returned by value
  and moved, not written through an out parameter.
- **`[[nodiscard]]`** on every function whose result is the point of calling
  it.
- **`explicit`** on single-argument constructors, so a conversion is never a
  surprise.
- **A precondition is checked at the boundary** and broken with an exception
  that names the bad value; past the boundary, the types carry the guarantee.
- **The tests are the first consumer.** A function that is awkward to call
  from `test/` is awkward to call from anywhere.

## References

- [Pattern code sketches](../../../.agents/skills/cpp-design/references/patterns.md)
