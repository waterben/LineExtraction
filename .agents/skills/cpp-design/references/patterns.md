# C++20 pattern sketches

Minimal code for each pattern in [the design skill](../SKILL.md)'s catalog,
for use in an architecture review or an API refactoring. The sketches use
generic names rather than any one domain's, and follow the repository's
formatting and naming.

## Concepts

Constrain a template so a wrong argument fails at the call site:

```cpp
#include <concepts>
#include <string>

template <typename T>
concept Named = requires(const T& value) {
  { value.name() } -> std::convertible_to<std::string>;
};

template <Named T>
std::string label(const T& value) {
  return "[" + std::string(value.name()) + "]";
}
```

## Strong types

Keep two quantities with the same representation apart:

```cpp
template <typename Tag, typename T = double>
class Strong {
 public:
  constexpr explicit Strong(T value) : value_(value) {}
  [[nodiscard]] constexpr T value() const { return value_; }
  auto operator<=>(const Strong&) const = default;

 private:
  T value_;
};

using Meters = Strong<struct MetersTag>;
using Seconds = Strong<struct SecondsTag>;

// Meters distance = Seconds{1.0};  // does not compile
```

## `std::variant` and a visitor

An operation over a closed set of types; adding a type without handling it
is a compile error:

```cpp
#include <string>
#include <variant>

template <typename... Fs>
struct Overloaded : Fs... {
  using Fs::operator()...;
};

using Value = std::variant<int, double, std::string>;

std::string to_string(const Value& value) {
  return std::visit(Overloaded{
                        [](int number) { return std::to_string(number); },
                        [](double number) { return std::to_string(number); },
                        [](const std::string& text) { return text; },
                    },
                    value);
}
```

## Type erasure

One interface over unrelated types, none of which inherits from anything:

```cpp
#include <memory>
#include <utility>

class AnyShape {
 public:
  template <typename T>
  explicit AnyShape(T shape) : impl_(std::make_unique<Model<T>>(std::move(shape))) {}

  [[nodiscard]] double area() const { return impl_->area(); }

 private:
  struct Concept {
    virtual ~Concept() = default;
    [[nodiscard]] virtual double area() const = 0;
  };

  template <typename T>
  struct Model final : Concept {
    explicit Model(T shape) : shape(std::move(shape)) {}
    [[nodiscard]] double area() const override { return shape.area(); }
    T shape;
  };

  std::unique_ptr<Concept> impl_;
};
```

Add a `clone()` to `Concept` when the erased type must be copyable.

## Strategy

An algorithm chosen at run time:

```cpp
#include <algorithm>
#include <functional>
#include <iterator>
#include <utility>
#include <vector>

class Filter {
 public:
  explicit Filter(std::function<bool(const Item&)> keep) : keep_(std::move(keep)) {}

  [[nodiscard]] std::vector<Item> apply(const std::vector<Item>& items) const {
    std::vector<Item> kept;
    std::ranges::copy_if(items, std::back_inserter(kept), keep_);
    return kept;
  }

 private:
  std::function<bool(const Item&)> keep_;
};
```

When the choice is known at compile time, a template parameter constrained
by `std::predicate<const Item&>` avoids the `std::function` indirection.

## CRTP mixin

Shared behavior with no virtual dispatch:

```cpp
#include <ostream>
#include <string>

template <typename Derived>
class Printable {
 public:
  void print(std::ostream& out) const { out << static_cast<const Derived&>(*this).to_string(); }
};

class Signal : public Printable<Signal> {
 public:
  [[nodiscard]] std::string to_string() const { return "Signal(" + name_ + ")"; }

 private:
  std::string name_;
};
```

## Policy-based design

N near-identical classes as one template; the behavior is chosen at compile
time, at no run-time cost:

```cpp
#include <cstddef>
#include <span>

template <typename Storage, typename Log>
class Processor {
 public:
  void process(std::span<const std::byte> data) {
    auto buffer = storage_.allocate(data.size());
    log_.note(data.size());
    // ... process into buffer ...
  }

 private:
  Storage storage_;
  Log log_;
};

using FastProcessor = Processor<PoolStorage, NoLog>;
using TracedProcessor = Processor<HeapStorage, StderrLog>;
```

Members rather than private bases keep the policies from leaking into the
class's interface.
