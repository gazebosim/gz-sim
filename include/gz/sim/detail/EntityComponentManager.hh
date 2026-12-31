/*
 * Copyright (C) 2018 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/
#ifndef GZ_SIM_DETAIL_ENTITYCOMPONENTMANAGER_HH_
#define GZ_SIM_DETAIL_ENTITYCOMPONENTMANAGER_HH_

#include <cstddef>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

#include <gz/math/Helpers.hh>

#include "gz/sim/EntityComponentManager.hh"

// Compute EnTT group IDs from each storage element's entt::type_hash
// (Component::typeId) instead of hashing __PRETTY_FUNCTION__, preventing
// collisions between components defined in anonymous namespaces across
// translation units.
// TODO(luca-della-vedova) Remove this specialization once
// https://github.com/skypjack/entt/pull/1361 is merged and released and the
// vendored EnTT copy is updated.
namespace entt
{
template <typename... Owned, typename... Get, typename... Exclude>
struct type_hash<
    basic_group<owned_t<Owned...>, get_t<Get...>, exclude_t<Exclude...>>>
{
  [[nodiscard]] static constexpr id_type value() noexcept
  {
    using params = internal::fnv_1a_params<>;
    id_type result = params::offset;

    const auto mix = [&result](const id_type _hash) noexcept
    {
      for (std::size_t pos{}; pos < sizeof(id_type); ++pos)
      {
        result = (result ^ static_cast<id_type>(
            (_hash >> (pos * 8u)) & 0xFFu)) * params::prime;
      }
    };

    mix(static_cast<id_type>(sizeof...(Owned)));
    (mix(entt::type_hash<
        std::remove_const_t<typename Owned::element_type>>::value()), ...);
    mix(static_cast<id_type>(sizeof...(Get)));
    (mix(entt::type_hash<
        std::remove_const_t<typename Get::element_type>>::value()), ...);
    mix(static_cast<id_type>(sizeof...(Exclude)));
    (mix(entt::type_hash<
        std::remove_const_t<typename Exclude::element_type>>::value()), ...);

    return result;
  }

  [[nodiscard]] constexpr operator id_type() const noexcept
  {
    return value();
  }
};
}  // namespace entt

namespace gz
{
namespace sim
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE {
//////////////////////////////////////////////////
namespace traits
{
  /// \brief Type trait that determines if an operator== is defined for `T`.
  template <typename, typename = std::void_t<>>
  struct HasEqualityOperator : std::false_type {};

  template <typename T>
  struct HasEqualityOperator<
      T, std::void_t<decltype(std::declval<T>() == std::declval<T>())>>
      : std::true_type
  {
  };
}

//////////////////////////////////////////////////
/// \brief Helper function to compare two objects of the same type using its
/// equality operator.
/// If `DataType` doesn't have an equality operator defined, it will return
/// false.
/// For floating-point types, `gz::math::equal` will be used.
template<typename DataType>
auto CompareData = [](const DataType &_a, const DataType &_b) -> bool
{
  // cppcheck-suppress syntaxError
  if constexpr (std::is_floating_point_v<DataType>)
  {
    return math::equal(_a, _b);
  }
  else if constexpr (traits::HasEqualityOperator<DataType>::value)
  {
    return _a == _b;
  }

  return false;
};

//////////////////////////////////////////////////
template<typename ComponentTypeT>
ComponentTypeT *EntityComponentManager::CreateComponent(const Entity _entity,
            const ComponentTypeT &_data)
{
  return static_cast<ComponentTypeT *>(this->CreateComponentImplementation(
      _entity, ComponentTypeT::typeId, &_data));
}

//////////////////////////////////////////////////
template<typename ComponentTypeT>
const ComponentTypeT *EntityComponentManager::Component(
    const Entity _entity) const
{
  return this->Registry().try_get<const ComponentTypeT>(_entity);
}

//////////////////////////////////////////////////
template<typename ComponentTypeT>
ComponentTypeT *EntityComponentManager::Component(const Entity _entity)
{
  return this->Registry().try_get<ComponentTypeT>(_entity);
}

//////////////////////////////////////////////////
template<typename ComponentTypeT>
ComponentTypeT *EntityComponentManager::ComponentDefault(Entity _entity,
    const typename ComponentTypeT::Type &_default)
{
  if (auto comp = this->Component<ComponentTypeT>(_entity))
  {
    return comp;
  }
  return this->CreateComponent(_entity, ComponentTypeT(_default));
}

//////////////////////////////////////////////////
template<typename ComponentTypeT>
std::optional<typename ComponentTypeT::Type>
    EntityComponentManager::ComponentData(const Entity _entity) const
{
  auto comp = this->Component<ComponentTypeT>(_entity);
  if (!comp)
    return std::nullopt;

  return std::make_optional(comp->Data());
}

//////////////////////////////////////////////////
template<typename ComponentTypeT>
bool EntityComponentManager::SetComponentData(const Entity _entity,
    const typename ComponentTypeT::Type &_data)
{
  auto comp = this->Component<ComponentTypeT>(_entity);

  if (nullptr == comp)
  {
    this->CreateComponent(_entity, ComponentTypeT(_data));
    return true;
  }

  return comp->SetData(_data, CompareData<typename ComponentTypeT::Type>);
}

//////////////////////////////////////////////////
namespace detail
{
  /// \brief Base class for enqueuing group creation.
  class GroupQueuer
  {
    public: virtual ~GroupQueuer() = default;
    public: virtual void CreateGroup(
                entt::basic_registry<Entity> &_registry) = 0;
  };

  /// \brief Implementation of GroupQueuer for a specific set of components.
  template<typename ...ComponentTypeTs>
  class GroupQueuerImpl : public GroupQueuer
  {
    /// \brief Creates a non owning group that can speed up iteration while
    /// not owning specific components for the requested component set.
    public: void CreateGroup(entt::basic_registry<Entity> &_registry) override
    {
      _registry.template group<>(entt::get<ComponentTypeTs...>);
    }
  };
}

// All the functions that directly iterate over a view (so all queries except
// ChildrenByComponents which iterates over children) try to iterate over a
// non owning group to improve performance.
// Non owning group creation changes the registry so it can only be done
// in non const contexts. For const contexts we check if a group exists. If
// it doesn't we enqueue its creation and just iterate over the view.
// Users are required to call EntityComponentManager::CreatePendingGroups()
// to make sure that enqueued groups are created to have maximum performance.
// Since the performance of single component views is actually better than
// single component groups, we avoid creating groups and just use views when
// only one component is being iterated.

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs>
Entity EntityComponentManager::EntityByComponents(
    const ComponentTypeTs &..._desiredComponents) const
{
  if constexpr (sizeof...(ComponentTypeTs) == 1)
  {
    auto view = this->Registry().template view<const ComponentTypeTs...>();
    for (auto &&[e, comp] : view.each())
    {
      if (((comp == _desiredComponents) && ...))
        return e;
    }
    return kNullEntity;
  }
  else
  {
    auto findMatch = [&](const auto &iterable) -> Entity
    {
      for (const auto e : iterable)
      {
        if (std::forward_as_tuple(_desiredComponents...) ==
            iterable.template get<const ComponentTypeTs...>(e))
          return e;
      }
      return kNullEntity;
    };

    if (auto group = this->Registry().template group_if_exists<>(
        entt::get<const ComponentTypeTs...>); group)
    {
      return findMatch(group);
    }

    // Enqueue group creation for next iteration
    this->EnqueueGroup({ComponentTypeTs::typeId...}, std::make_unique<
        detail::GroupQueuerImpl<std::remove_const_t<ComponentTypeTs>...>>());

    return findMatch(
        this->Registry().template view<const ComponentTypeTs...>());
  }
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs>
std::vector<Entity> EntityComponentManager::EntitiesByComponents(
    const ComponentTypeTs &..._desiredComponents) const
{
  auto findMatches = [&](const auto &iterable)
  {
    std::vector<Entity> result;
    // Compare tuples instead of folding over _desiredComponents in the inner
    // lambda: MSVC 19.29 at C++20 loses the captured pack there.
    const auto desired = std::forward_as_tuple(_desiredComponents...);
    iterable.each([&](auto e, const auto &... comp)
    {
      if (std::forward_as_tuple(comp...) == desired)
        result.push_back(e);
    });
    return result;
  };
  if constexpr (sizeof...(ComponentTypeTs) == 1)
  {
    return findMatches(
        this->Registry().template view<const ComponentTypeTs...>());
  }
  else
  {
    if (auto group = this->Registry().template group_if_exists<>(
        entt::get<const ComponentTypeTs...>); group)
    {
      return findMatches(group);
    }
    // Enqueue group creation for next iteration
    this->EnqueueGroup({ComponentTypeTs::typeId...}, std::make_unique<
        detail::GroupQueuerImpl<std::remove_const_t<ComponentTypeTs>...>>());

    return findMatches(
        this->Registry().template view<const ComponentTypeTs...>());
  }
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs>
std::vector<Entity> EntityComponentManager::ChildrenByComponents(Entity _parent,
     const ComponentTypeTs &..._desiredComponents) const
{
  std::vector<Entity> result;
  const auto* children = this->Registry().template try_get<Children>(_parent);
  if (!children)
    return result;

  auto view = this->Registry().template view<const ComponentTypeTs...>();

  for (const Entity e : children->data)
  {
    if (!view.contains(e))
      continue;
    bool match = ((view.template get<ComponentTypeTs>(e) ==
          _desiredComponents) && ...);

    if (match)
      result.push_back(e);
  }

  return result;
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs, typename Func>
void EntityComponentManager::EachNoCache(Func &&_f) const
{
  // Caching doesn't exist anymore so this is functionally equivalent
  this->Each<ComponentTypeTs...>(std::forward<Func>(_f));
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs, typename Func>
void EntityComponentManager::EachNoCache(Func &&_f)
{
  // Caching doesn't exist anymore so this is functionally equivalent
  this->Each<ComponentTypeTs...>(std::forward<Func>(_f));
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs, typename Func>
void EntityComponentManager::Each(Func &&_f) const
{
  if constexpr (sizeof...(ComponentTypeTs) == 1)
  {
    auto view = this->Registry().template view<const ComponentTypeTs...>();
    for (auto &&[entity, comp] : view.each())
    {
      if (!_f(entity, std::addressof(comp)))
        break;
    }
  }
  else
  {
    auto iterate = [&](const auto &iterable)
    {
      for (const auto entity : iterable)
      {
        if (!_f(entity, std::addressof(
                iterable.template get<const ComponentTypeTs>(entity))...))
          break;
      }
    };

    if (auto group = this->Registry().template group_if_exists<>(
        entt::get<const ComponentTypeTs...>); group)
    {
      iterate(group);
      return;
    }

    // Enqueue group creation for next iteration
    this->EnqueueGroup({ComponentTypeTs::typeId...}, std::make_unique<
        detail::GroupQueuerImpl<std::remove_const_t<ComponentTypeTs>...>>());

    iterate(this->Registry().template view<const ComponentTypeTs...>());
  }
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs, typename Func>
void EntityComponentManager::Each(Func &&_f)
{
  if constexpr (sizeof...(ComponentTypeTs) == 1)
  {
    auto view = this->Registry().template view<ComponentTypeTs...>();
    for (auto &&[entity, comp] : view.each())
    {
      if (!_f(entity, std::addressof(comp)))
        break;
    }
  }
  else
  {
    const auto group =
      this->Registry().template group<>(entt::get<ComponentTypeTs...>);
    for (const auto entity : group)
    {
      if (!_f(entity, std::addressof(
              group.template get<ComponentTypeTs>(entity))...))
        break;
    }
  }
}

//////////////////////////////////////////////////
template <class Function, class... ComponentTypeTs>
void EntityComponentManager::ForEach(Function _f,
    const ComponentTypeTs &... _components)
{
  // This function is not used anymore.
  (_f(_components), ...);
}

// This (and following functions) use views to avoid the overhead of groups.
// Entities are marked as new / removed only for one cycle so these queries
// tend to be fairly small.
//////////////////////////////////////////////////
template <typename... ComponentTypeTs, typename Func>
void EntityComponentManager::EachNew(Func &&_f)
{
  // Nothing to do if no entity was created since the last
  // ClearNewlyCreatedEntities call: skip the view lookup entirely.
  if (!this->HasNewEntities())
    return;

  auto view = this->Registry().template view<NewEntity, ComponentTypeTs...>();

  // Iterate over the entities in the view, and invoke the callback
  // function.
  for (const auto entity : view)
  {
    if (!_f(entity, (
            std::addressof(view.template get<ComponentTypeTs>(entity)))...))
      break;
  }
}

//////////////////////////////////////////////////
template <typename... ComponentTypeTs, typename Func>
void EntityComponentManager::EachNew(Func &&_f) const
{
  // Nothing to do if no entity was created since the last
  // ClearNewlyCreatedEntities call: skip the view lookup entirely.
  if (!this->HasNewEntities())
    return;

  auto view = this->Registry().template view<
    const NewEntity, const ComponentTypeTs...>();

  // Iterate over the entities in the view, and invoke the callback
  // function.
  for (const auto entity : view)
  {
    if (!_f(entity, std::addressof(
            view.template get<const ComponentTypeTs>(entity))...))
      break;
  }
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs, typename Func>
void EntityComponentManager::EachRemoved(Func &&_f) const
{
  // Nothing to do if no entity is marked for removal: skip the view lookup
  // entirely.
  if (!this->HasEntitiesMarkedForRemoval())
    return;

  auto view = this->Registry().template view<
    const RemoveEntity, const ComponentTypeTs...>();

  // Iterate over the entities in the view, and invoke the callback
  // function.
  for (const auto entity : view)
  {
    if (!_f(entity, std::addressof(
            view.template get<const ComponentTypeTs>(entity))...))
      break;
  }
}

//////////////////////////////////////////////////
template<typename ComponentTypeT>
bool EntityComponentManager::RemoveComponent(Entity _entity)
{
  return this->RemoveComponent(_entity, ComponentTypeT::typeId);
}
}
}
}

#endif
