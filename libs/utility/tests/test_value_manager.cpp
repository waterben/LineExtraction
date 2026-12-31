//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file test_value_manager.cpp
/// @brief Unit tests for value manager utilities.

#include <utility/value_manager.hpp>

#include <gtest/gtest.h>

using lsfm::Value;
using lsfm::ValueManager;

namespace {
struct MyVM : public ValueManager {
  int alpha{0};
  bool beta{false};

  MyVM() {
    add(
        "alpha",
        [this](const Value& v) {
          if (&v != &Value::NAV()) alpha = v.get<int>();
          return Value(alpha);
        },
        "alpha parameter");
    add(
        "beta",
        [this](const Value& v) {
          if (&v != &Value::NAV()) beta = v.get<bool>();
          return Value(beta);
        },
        "beta flag");
  }
};
}  // namespace

TEST(ValueManagerTest, ListAndGet) {
  MyVM vm;
  auto vals = vm.values();
  ASSERT_EQ(vals.size(), 2u);
  EXPECT_EQ(vm.value("alpha").get<int>(), 0);
  EXPECT_EQ(vm.value("beta").get<bool>(), false);
}

TEST(ValueManagerTest, SetByNameAndIndex) {
  MyVM vm;
  vm.value("alpha", Value(5));
  EXPECT_EQ(vm.value("alpha").get<int>(), 5);

  // set by index (index 1 points to second entry)
  vm.value(static_cast<size_t>(1), Value(true));
  EXPECT_TRUE(vm.value("beta").get<bool>());
}

TEST(ValueManagerTest, SetByInitializerList) {
  MyVM vm;
  vm.value({{"alpha", 3}, {"beta", true}});
  EXPECT_EQ(vm.value("alpha").get<int>(), 3);
  EXPECT_TRUE(vm.value("beta").get<bool>());
}

TEST(ValueManagerTest, IndexBehindTheLastParameterHasNoValue) {
  MyVM vm;
  const size_t behind = vm.values().size();
  EXPECT_TRUE(vm.valuePair(behind).name.empty());
  EXPECT_EQ(vm.valuePair(behind - 1).name, "beta");
  EXPECT_EQ(vm.value(behind).get<double>(), 0);
  vm.value(behind, Value(7));
  EXPECT_EQ(vm.value("alpha").get<int>(), 0);
  EXPECT_FALSE(vm.value("beta").get<bool>());
}

namespace {

/// @brief One setting of its own, registered by member function.
struct Inner : public lsfm::ValueManager {
  int size{1};
  Inner() { this->add("inner_size", &Inner::valueSize); }
  lsfm::Value valueSize(const lsfm::Value& v = lsfm::Value::NAV()) {
    if (v.type()) size = v.getInt();
    return size;
  }
};

/// @brief A setting of its own and those of a member, as the detectors register them.
struct Outer : public lsfm::ValueManager {
  Inner inner{};
  int count{2};
  Outer() {
    this->addMember(&Outer::inner);
    this->add("count", &Outer::valueCount);
  }
  lsfm::Value valueCount(const lsfm::Value& v = lsfm::Value::NAV()) {
    if (v.type()) count = v.getInt();
    return count;
  }
};

/// @brief Set both settings of target and expect source to keep its values.
void expectOwnSettings(Outer& target, const Outer& source) {
  target.value("count", lsfm::Value(20));
  target.value("inner_size", lsfm::Value(10));
  EXPECT_EQ(target.count, 20);
  EXPECT_EQ(target.inner.size, 10);
  EXPECT_EQ(target.value("count").getInt(), 20);
  EXPECT_EQ(target.value("inner_size").getInt(), 10);
  EXPECT_EQ(source.count, 2);
  EXPECT_EQ(source.inner.size, 1);
}

}  // namespace

TEST(ValueManagerCopyTest, ACopySetsItsOwnValues) {
  Outer source;
  Outer copy(source);
  expectOwnSettings(copy, source);
}

TEST(ValueManagerCopyTest, AMovedObjectSetsItsOwnValues) {
  auto source = std::make_unique<Outer>();
  Outer moved(std::move(*source));
  source.reset();
  moved.value("inner_size", lsfm::Value(10));
  EXPECT_EQ(moved.inner.size, 10);
}

TEST(ValueManagerCopyTest, AnAssignedObjectSetsItsOwnValues) {
  Outer source;
  Outer copied;
  copied = source;
  expectOwnSettings(copied, source);

  Outer moved;
  moved = Outer();
  expectOwnSettings(moved, source);
}
