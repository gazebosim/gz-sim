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
  /// \brief Helper trait to split a template parameter pack into required
  /// (`Get`) and excluded (`Exclude`) component type lists.
  template <typename T>
  struct ComponentTypeSplit
  {
    using Get = entt::type_list<T>;
    using Exclude = entt::type_list<>;
  };

  template <typename... ExcludeTs>
  struct ComponentTypeSplit<entt::exclude_t<ExcludeTs...>>
  {
    using Get = entt::type_list<>;
    using Exclude = entt::type_list<const ExcludeTs...>;
  };

  template <typename GetList, typename ExcludeList>
  struct QueryHelper;

  template <typename... GetTs, typename... ExcludeTs>
  struct QueryHelper<entt::type_list<GetTs...>, entt::type_list<ExcludeTs...>>
  {
    static constexpr bool kSingleView =
        sizeof...(GetTs) == 1 && sizeof...(ExcludeTs) == 0;
    using Get = entt::get_t<GetTs...>;
    using Exclude = entt::exclude_t<ExcludeTs...>;

    static std::vector<ComponentTypeId> GroupIds()
    {
      // Use an invalid component type ID as a delimiter between required (Get)
      // and excluded (Exclude) components so queries with the same component
      // types split differently (e.g. Each<A, B, Exclude<C>> vs
      // Each<A, Exclude<B, C>>) do not collide in the pendingGroups map.
      return {GetTs::typeId..., kComponentTypeIdInvalid, ExcludeTs::typeId...};
    }

    template <typename... PrefixTs, typename RegistryT>
    static auto View(RegistryT &_reg)
    {
      return _reg.template view<PrefixTs..., GetTs...>(Exclude{});
    }

    template <typename Func, typename Iterable>
    static bool Invoke(Func &_f, Iterable &_it, Entity _e)
    {
      return _f(_e, std::addressof(_it.template get<GetTs>(_e))...);
    }
  };

  template <typename... Ts>
  using FilterComponentTypes = QueryHelper<
      entt::type_list_cat_t<typename ComponentTypeSplit<Ts>::Get...>,
      entt::type_list_cat_t<typename ComponentTypeSplit<Ts>::Exclude...>>;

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
      using Query = FilterComponentTypes<ComponentTypeTs...>;
      _registry.template group<>(
          typename Query::Get{}, typename Query::Exclude{});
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
  using Query = detail::FilterComponentTypes<ComponentTypeTs...>;
  if constexpr (Query::kSingleView)
  {
    auto view = Query::View(this->Registry());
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
        if (!Query::Invoke(_f, iterable, entity))
          break;
      }
    };

    if (auto group = this->Registry().template group_if_exists<>(
        typename Query::Get{}, typename Query::Exclude{}); group)
    {
      iterate(group);
      return;
    }

    // Enqueue group creation for next iteration
    this->EnqueueGroup(Query::GroupIds(), std::make_unique<
        detail::GroupQueuerImpl<std::remove_const_t<ComponentTypeTs>...>>());

    iterate(Query::View(this->Registry()));
  }
}

//////////////////////////////////////////////////
template<typename ...ComponentTypeTs, typename Func>
void EntityComponentManager::Each(Func &&_f)
{
  using Query = detail::FilterComponentTypes<ComponentTypeTs...>;
  if constexpr (Query::kSingleView)
  {
    auto view = Query::View(this->Registry());
    for (auto &&[entity, comp] : view.each())
    {
      if (!_f(entity, std::addressof(comp)))
        break;
    }
  }
  else
  {
    const auto group = this->Registry().template group<>(
        typename Query::Get{}, typename Query::Exclude{});
    for (const auto entity : group)
    {
      if (!Query::Invoke(_f, group, entity))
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

  using Query = detail::FilterComponentTypes<ComponentTypeTs...>;
  auto view = Query::template View<NewEntity>(this->Registry());

  // Iterate over the entities in the view, and invoke the callback
  // function.
  for (const auto entity : view)
  {
    if (!Query::Invoke(_f, view, entity))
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

  using Query = detail::FilterComponentTypes<ComponentTypeTs...>;
  auto view = Query::template View<NewEntity>(this->Registry());

  // Iterate over the entities in the view, and invoke the callback
  // function.
  for (const auto entity : view)
  {
    if (!Query::Invoke(_f, view, entity))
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

  using Query = detail::FilterComponentTypes<ComponentTypeTs...>;
  auto view = Query::template View<RemoveEntity>(this->Registry());

  // Iterate over the entities in the view, and invoke the callback
  // function.
  for (const auto entity : view)
  {
    if (!Query::Invoke(_f, view, entity))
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
