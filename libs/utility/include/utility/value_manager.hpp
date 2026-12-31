//*****************************************************************************************
/// \copyright (c) 2016-2026 Benjamin Wassermann
// ---------------------------------------------------------------------------------------
// This file is part of LineExtraction and is licensed under the MIT License.
// See the LICENSE file at the project root for more information.
//*****************************************************************************************
/// @file value_manager.hpp
/// @brief Runtime parameter management via name-value pairs.

#pragma once

#include <utility/value.hpp>

#include <functional>
#include <initializer_list>
#include <map>
#include <vector>


namespace lsfm {

/// @brief Base class for managing runtime-configurable parameters.
///
/// ValueManager provides a generic interface for setting and getting algorithm
/// parameters by name. Classes inherit from ValueManager and register their
/// parameters via functors that handle get/set operations.
///
/// A parameter that is registered with a member function, with addOwned() or with
/// addMember() belongs to the object, not to the address it had: a copy, a moved
/// and an assigned object set and read their own parameters.
class ValueManager {
 protected:
  /// @brief Functor type for get/set operations.
  typedef std::function<Value(const Value& v)> Functor;

  /// @brief Functor that is handed the object whose parameter is asked for.
  typedef std::function<Value(ValueManager& owner, const Value& v)> OwnerFunctor;

  /// @brief Internal entry storing a parameter's functor and description.
  struct ValueEntry {
    std::string description{};  ///< @brief Human-readable parameter description.
    OwnerFunctor func{};        ///< @brief Functor for get (NAV input) or set operations.

    ValueEntry() = default;

    /// @brief Construct with functor and optional description.
    /// @param f Functor handling get/set.
    /// @param dsc Parameter description.
    ValueEntry(OwnerFunctor f, std::string dsc = std::string()) : description(std::move(dsc)), func(std::move(f)) {}
  };

  typedef std::map<std::string, ValueEntry> ValueMap;
  ValueMap values_{};  ///< @brief Map of registered parameter names to entries.

  /// @brief Default constructor.
  ValueManager() {}

  /// @brief Copy constructor.
  /// @param om ValueManager to copy parameters from.
  ValueManager(const ValueManager& om) : values_(om.values_) {}

  /// @brief Move constructor.
  /// @param om ValueManager to move parameters from.
  ValueManager(ValueManager&& om) noexcept : values_(std::move(om.values_)) {}

  /// @brief Copy assignment operator.
  /// @param om ValueManager to copy parameters from.
  /// @return Reference to this.
  ValueManager& operator=(const ValueManager& om) {
    if (this != &om) {
      values_ = om.values_;
    }
    return *this;
  }

  /// @brief Move assignment operator.
  /// @param om ValueManager to move parameters from.
  /// @return Reference to this.
  ValueManager& operator=(ValueManager&& om) noexcept {
    if (this != &om) {
      values_ = std::move(om.values_);
    }
    return *this;
  }

  /// @brief Register a new parameter.
  ///
  /// The functor is copied with the object as it is, so whatever it captures stays the same. For a parameter of
  /// the object itself, register a member function or use addOwned().
  /// @param name Parameter name (key).
  /// @param func Functor: returns current value when called with NAV, sets when called with value.
  /// @param dsc Optional description.
  void add(const std::string& name, const Functor& func, const std::string& dsc = std::string()) {
    values_[name] = ValueEntry([func](ValueManager& /*owner*/, const Value& v) { return func(v); }, dsc);
  }

  /// @brief Register a member function as a parameter.
  /// @tparam C Class of the object, derived from ValueManager.
  /// @param name Parameter name (key).
  /// @param method Returns the current value when called with NAV, sets it when called with a value.
  /// @param dsc Optional description.
  template <class C>
  void add(const std::string& name, Value (C::*method)(const Value&), const std::string& dsc = std::string()) {
    addOwned<C>(name, [method](C& self, const Value& v) { return (self.*method)(v); }, dsc);
  }

  /// @brief Register a parameter of the object that a function reads and sets.
  /// @tparam C Class of the object, derived from ValueManager.
  /// @tparam F Callable as Value(C&, const Value&).
  /// @param name Parameter name (key).
  /// @param func Is handed the object: returns the current value when called with NAV, sets it otherwise.
  /// @param dsc Optional description.
  template <class C, class F>
  void addOwned(const std::string& name, F func, const std::string& dsc = std::string()) {
    values_[name] = ValueEntry(
        [func = std::move(func)](ValueManager& owner, const Value& v) {
          // fails for a copy of only a base part of C, which does not have the parameter
          C* self = dynamic_cast<C*>(&owner);
          return self ? Value(func(*self, v)) : Value(Value::NAV());
        },
        dsc);
  }

  /// @brief Merge the parameters of a member of this object, if it is a ValueManager.
  ///
  /// A parameter of the member replaces one of the same name. It stays with the member of the object that holds
  /// it, also after a copy.
  /// @tparam C Class of the object, derived from ValueManager.
  /// @tparam M Type of the member; one that is no ValueManager adds nothing.
  /// @param member Pointer to the member.
  template <class C, class M>
  void addMember(M C::* member) {
    C* self = dynamic_cast<C*>(this);
    if (!self) return;
    const ValueManager* part = dynamic_cast<const ValueManager*>(&(self->*member));
    if (!part) return;
    for (const auto& entry : part->values_) {
      const OwnerFunctor func = entry.second.func;
      values_[entry.first] = ValueEntry(
          [member, func](ValueManager& owner, const Value& v) {
            C* obj = dynamic_cast<C*>(&owner);
            ValueManager* sub = obj ? dynamic_cast<ValueManager*>(&(obj->*member)) : nullptr;
            return sub ? func(*sub, v) : Value(Value::NAV());
          },
          entry.second.description);
    }
  }

  /// @brief Merge parameters from another ValueManager.
  ///
  /// The parameters keep acting on @p vm, also in a copy of this object. For a member of this object use
  /// addMember().
  /// @tparam VM Type derived from ValueManager.
  /// @param vm Manager whose parameters to add.
  template <class VM>
  void addManager(const VM& vm) {
    const ValueManager* tmp = dynamic_cast<const ValueManager*>(&vm);
    if (tmp) addManager(*tmp);
  }

  /// @brief The object as the functors take it. They only change it when they are given a value.
  /// @return This object, without const
  ValueManager& mutableSelf() const {
    return const_cast<ValueManager&>(*this);  // NOLINT(cppcoreguidelines-pro-type-const-cast)
  }

  /// @brief Called when a value is set for a name that is not registered.
  ///
  /// Does nothing, so such a name is ignored. A class that wants to report it overrides this function.
  virtual void unknownName(const std::string& /*name*/) {}

 public:
  virtual ~ValueManager() = default;

  /// @brief Container for parameter name, value, and description.
  struct NameValuePair {
    std::string name{};         ///< @brief Parameter name.
    std::string description{};  ///< @brief Parameter description.
    Value value{};              ///< @brief Current parameter value.

    NameValuePair() = default;

    /// @brief Construct with name, value, and optional description.
    ///
    /// @param n Parameter name.
    /// @param v Parameter value.
    /// @param d Parameter description.
    NameValuePair(std::string n, const Value& v, std::string d = std::string())
        : name(std::move(n)), description(std::move(d)), value(v) {}
  };


  /// @brief Vector of name-value pairs.
  typedef std::vector<NameValuePair> NameValueVector;
  /// @brief Initializer list type.
  typedef std::initializer_list<NameValuePair> InitializerList;

  /// @brief Get all registered parameters.
  /// @return Vector of all name-value pairs.
  inline NameValueVector values() const {
    NameValueVector ret;
    for_each(values_.begin(), values_.end(), [this, &ret](const std::pair<const std::string, ValueEntry>& e) {
      ret.push_back(NameValuePair(e.first, e.second.func(mutableSelf(), Value::NAV()), e.second.description));
    });
    return ret;
  }

  /// @brief Get parameter by name as NameValuePair.
  /// @param name Parameter name.
  /// @return NameValuePair or empty if not found.
  NameValuePair valuePair(const std::string& name) const {
    ValueMap::const_iterator f = values_.find(name);
    if (f != values_.end())
      return NameValuePair(f->first, f->second.func(mutableSelf(), Value::NAV()), f->second.description);
    return NameValuePair();
  }

  /// @brief Get parameter by index as NameValuePair.
  /// @param idx Parameter index.
  /// @return NameValuePair or empty if index out of range.
  NameValuePair valuePair(size_t idx) const {
    if (idx >= values_.size()) return NameValuePair();
    ValueMap::const_iterator f = values_.begin();
    for (size_t i = 0; i != idx; ++i, ++f);
    return NameValuePair(f->first, f->second.func(mutableSelf(), Value::NAV()), f->second.description);
  }

  /// @brief Get parameter value by name.
  /// @param name Parameter name.
  /// @return Value or empty Value if not found.
  Value value(const std::string& name) const {
    ValueMap::const_iterator f = values_.find(name);
    if (f != values_.end()) return f->second.func(mutableSelf(), Value::NAV());
    return Value();
  }

  /// @brief Get parameter value by index.
  /// @param idx Parameter index.
  /// @return Value or empty Value if index out of range.
  Value value(size_t idx) const {
    if (idx >= values_.size()) return Value();
    ValueMap::const_iterator f = values_.begin();
    for (size_t i = 0; i != idx; ++i, ++f);
    return f->second.func(mutableSelf(), Value::NAV());
  }

  /// @brief Set parameter value by name.
  ///
  /// A name that is not registered is ignored, unless the class reports it.
  /// @param name Parameter name.
  /// @param value New value to set.
  inline void value(const std::string& name, const Value& value) {
    ValueMap::iterator f = values_.find(name);
    if (f != values_.end())
      f->second.func(*this, value);
    else
      unknownName(name);
  }

  /// @brief Set parameter value by index.
  /// @param idx Parameter index.
  /// @param value New value to set.
  inline void value(size_t idx, const Value& value) {
    if (idx >= values_.size()) return;
    ValueMap::iterator f = values_.begin();
    for (size_t i = 0; i != idx; ++i, ++f);
    f->second.func(*this, value);
  }

  /// @brief Set parameter from NameValuePair.
  /// @param p Name-value pair to set.
  inline void value(const NameValuePair& p) { value(p.name, p.value); }

  /// @brief Set multiple parameters from vector.
  /// @param v Vector of name-value pairs.
  inline void value(const NameValueVector& v) {
    for_each(v.begin(), v.end(), [this](const NameValuePair& p) { this->value(p.name, p.value); });
  }

  /// @brief Set multiple parameters from initializer list.
  /// @param list Initializer list of name-value pairs.
  inline void value(InitializerList list) {
    std::for_each(list.begin(), list.end(), [this](const NameValuePair& p) { this->value(p.name, p.value); });
  }
};

/// @brief Specialization to merge all parameters from another ValueManager.
///
/// A parameter of @p vm replaces one of the same name. It still acts on @p vm, which has to outlive the use of the
/// parameter here.
/// @param vm Manager whose parameters to add.
template <>
inline void ValueManager::addManager<ValueManager>(const ValueManager& vm) {
  ValueManager* target = &vm.mutableSelf();
  for (const auto& entry : vm.values_) {
    const OwnerFunctor func = entry.second.func;
    values_[entry.first] = ValueEntry(
        [target, func](ValueManager& /*owner*/, const Value& v) { return func(*target, v); }, entry.second.description);
  }
}

/// @brief Shorthand for NameValuePair.
typedef ValueManager::NameValuePair NV;
/// @brief Shorthand for InitializerList.
typedef ValueManager::InitializerList IL;
}  // namespace lsfm
