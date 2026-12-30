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

#include "gz/sim/EntityComponentManager.hh"
#include "EntityComponentManagerDiff.hh"

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/common/Profiler.hh>

#include "gz/sim/components/CanonicalLink.hh"
#include "gz/sim/components/ChildLinkName.hh"
#include "gz/sim/components/Component.hh"
#include "gz/sim/components/DetachableJoint.hh"
#include "gz/sim/components/Factory.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Namespace.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/components/ParentLinkName.hh"
#include "gz/sim/components/Recreate.hh"
#include "gz/sim/components/World.hh"

#include "gz/sim/detail/vendor/entt/entity/handle.hpp"
#include "gz/sim/detail/vendor/entt/entity/runtime_view.hpp"

using namespace gz;
using namespace sim;

namespace
{
  /// \brief Component construction hook that updates Children component
  /// when a components::ParentEntity is created.
  /// \param[in] _registry Registry where the event was triggered.
  /// \param[in] _entity Entity where the components was just added.
  void OnParentEntityConstruct(entt::basic_registry<Entity> &_registry,
      Entity _entity)
  {
    const auto &parentComp = _registry.get<components::ParentEntity>(_entity);
    const Entity parentEntity = parentComp.Data();
    if (!_registry.valid(parentEntity))
    {
      gzerr << "Failed setting parent for entity " << _entity << " to "
            << parentEntity << ", parent entity is not valid" << std::endl;
      return;
    }
    auto &children = _registry.get_or_emplace<Children>(parentEntity);
    children.data.insert(_entity);
  }

  /// \brief Component destruction hook that updates Children component
  /// when a components::ParentEntity is destroyed.
  /// \param[in] _registry Registry where the event was triggered.
  /// \param[in] _entity Entity where the components was just destroyed.
  void OnParentEntityDestroy(entt::basic_registry<Entity> &_registry,
      Entity _entity)
  {
    const auto &parentComp = _registry.get<components::ParentEntity>(_entity);
    const Entity parentEntity = parentComp.Data();
    auto *children = _registry.try_get<Children>(parentEntity);
    if (children)
    {
      children->data.erase(_entity);
    }
  }

  /// \brief Internal component to mark an entity as Pinned (cannot be deleted).
  struct PinnedEntity { };

  /// \brief Internal component to mark an entity as having at least one of its
  /// components modified.
  struct ModifiedComponent { };

  /// \brief Internal component containing the components marked as one time
  /// changed for the specific entity.
  struct OneTimeChangedComponents {
    std::unordered_set<ComponentTypeId> data;
  };

  /// \brief Internal component containing the components marked as periodic
  /// changed for the specific entity.
  struct PeriodicChangedComponents {
    std::unordered_set<ComponentTypeId> data;
  };

  /// \brief Internal component containing the components that were removed
  /// from the entity.
  struct RemovedComponents {
    std::unordered_set<ComponentTypeId> data;
  };

  /// \brief Maximum sequential entity ID representable in EnTT's lower
  /// entity-index bits with version 0, excluding entt::null.
  constexpr Entity kMaxEntityId = entt::entt_traits<Entity>::entity_mask - 1u;
}

class gz::sim::EntityComponentManagerPrivate
{
  /// \brief Check whether an entity's EnTT sparse slot is currently live,
  /// regardless of version bits.
  /// \param[in] _entity Entity ID to test.
  /// \return True if a live entity occupies the same EnTT entity index.
  public: bool EntitySlotInUse(Entity _entity) const;

  /// \brief Implementation of the CreateEntity function, which takes a specific
  /// entity as input.
  /// \param[in] _entity Entity to be created.
  /// \return Created entity, which matches the input, or kNullEntity if
  /// invalid or its EnTT entity slot is already in use.
  public: Entity CreateEntityImplementation(Entity _entity);

  /// \brief Recursively insert an entity and all its descendants into a given
  /// set by traversing components::Children.
  /// \param[in] _entity Entity to be inserted.
  /// \param[in, out] _set Set to be filled.
  public: void InsertEntityRecursive(Entity _entity,
      std::unordered_set<Entity> &_set);

  /// \brief Copies the contents of `_from` into this object.
  /// \note This is a member function instead of a copy constructor so that
  /// it can have additional parameters if the need arises in the future.
  /// Additionally, not every data member is copied making its behavior
  /// different from what would be expected from a copy constructor.
  /// \param[in] _from Object to copy from
  public: void CopyFrom(const EntityComponentManagerPrivate &_from);

  /// \brief Create a message for the removed components
  /// \param[in] _entity Entity with the removed components
  /// \param[in, out] _msg Entity message
  /// \param[in] _types _types Type IDs of components to be serialized. Leave
  /// empty to get all removed components.
  public: void SetRemovedComponentsMsgs(Entity &_entity,
      msgs::SerializedEntity *_msg,
      const std::unordered_set<ComponentTypeId> &_types = {});

  /// \brief Create a message for the removed components
  /// \param[in] _entity Entity with the removed components
  /// \param[in, out] _msg State message
  /// \param[in] _types _types Type IDs of components to be serialized. Leave
  /// empty to get all removed components.
  public: void SetRemovedComponentsMsgs(Entity &_entity,
      msgs::SerializedStateMap &_msg,
      const std::unordered_set<ComponentTypeId> &_types = {});

  /// \brief Add newly modified (created/modified/removed) components to
  /// modifiedComponents list. The entity is added to the list when it is not
  /// a newly created entity or is not an entity to be removed
  /// \param[in] _entity Entity that has component newly modified
  public: void AddModifiedComponent(const Entity &_entity);

  /// \brief Copies all the components for the requested entity from a registry
  /// to `this->registry`.
  /// \param[in] _entity The entity to copy components for.
  /// \param[in] _fromRegistry The registry to copy components from.
  public: void CopyComponents(const Entity &_entity,
      const entt::basic_registry<Entity> &_fromRegistry);

  /// \brief Set a cloned joint's parent or child link name.
  /// \param[in] _joint The cloned joint.
  /// \param[in] _originalLink The original joint's parent or child link.
  /// \param[in] _ecm Entity component manager.
  /// \tparam The component type, which must be either
  /// components::ParentLinkName or components::ChildLinkName
  /// \return True if _joint's parent or child link name was set.
  /// False otherwise
  /// \note This method should only be called in EntityComponentManager::Clone.
  /// This is a temporary workaround until we find a way to clone entities and
  /// components that don't require special treatment for particular component
  /// types.
  public: template<typename ComponentTypeT>
          bool ClonedJointLinkName(Entity _joint, Entity _originalLink,
              EntityComponentManager *_ecm);

  /// \brief Keep track of entities already used to ensure uniqueness.
  public: uint64_t entityCount{0};

  /// \brief During cloning, we populate two maps:
  ///  - map of cloned model entities to the non-cloned model's canonical link
  ///  - map of non-cloned canonical links to the cloned canonical link
  /// After cloning is done, these maps can be used to update the cloned model's
  /// canonical link to be the cloned canonical link instead of the original
  /// model's canonical link. We populate maps during cloning and then update
  /// canonical links after cloning since cloning is done top-down, and
  /// canonical links are children of models (when a model is cloned, its
  /// canonical link has not been cloned yet, so we have no way of knowing what
  /// to set the cloned model's canonical link to until the canonical link has
  /// been cloned).
  /// \TODO(anyone) We shouldn't be giving canonical links special treatment.
  /// This may happen to any component that holds an Entity, so we should figure
  /// out a way to generalize this for any such component.
  public: std::unordered_map<Entity, Entity> oldModelCanonicalLink;

  /// \brief See above
  public: std::unordered_map<Entity, Entity> oldToClonedCanonicalLink;

  /// \brief During cloning, we populate two maps:
  ///  - map of link entities to their cloned link
  ///  - map of cloned joint entities to the original joint entity's parent and
  ///    child links
  /// After cloning is done, these maps can be used to update the cloned joint
  /// entity's parent and child links to the cloned parent and child links.
  /// \TODO(anyone) We shouldn't be giving joints special treatment.
  /// We should figure out a way to update a joint's parent/child links without
  /// having to explicitly search/track for the cloned links.
  public: std::unordered_map<Entity, Entity> originalToClonedLink;

  /// \brief See above
  /// The key is the cloned joint entity, and the value is a pair where the
  /// first element is the original joint's parent link, and the second element
  /// is the original joint's child link
  public: std::unordered_map<Entity, std::pair<Entity, Entity>>
          clonedToOriginalJointLinks;

  /// \brief Groups that are pending to be created, mapped by component types.
  public: std::map<std::vector<ComponentTypeId>,
              std::unique_ptr<detail::GroupQueuer>> pendingGroups;

  /// \brief All groups that have been created.
  public: std::vector<std::unique_ptr<detail::GroupQueuer>> allGroups;

  /// \brief Mutex to protect pendingGroups and allGroups.
  public: mutable std::mutex groupMutex;

  /// \brief Registry.
  public: entt::basic_registry<Entity> registry;
};

//////////////////////////////////////////////////
entt::basic_registry<Entity> &EntityComponentManager::Registry()
{
  return this->dataPtr->registry;
}

//////////////////////////////////////////////////
const entt::basic_registry<Entity> &EntityComponentManager::Registry() const
{
  return this->dataPtr->registry;
}

//////////////////////////////////////////////////
void EntityComponentManager::CreatePendingGroups()
{
  std::lock_guard<std::mutex> lock(this->dataPtr->groupMutex);
  for (auto &[types, group] : this->dataPtr->pendingGroups)
  {
    group->CreateGroup(this->Registry());
    this->dataPtr->allGroups.push_back(std::move(group));
  }
  this->dataPtr->pendingGroups.clear();
}

//////////////////////////////////////////////////
void EntityComponentManager::EnqueueGroup(
    const std::vector<ComponentTypeId> &_types,
    std::unique_ptr<detail::GroupQueuer> _queuer) const
{
  std::lock_guard<std::mutex> lock(this->dataPtr->groupMutex);
  this->dataPtr->pendingGroups.try_emplace(_types, std::move(_queuer));
}

//////////////////////////////////////////////////
EntityComponentManager::EntityComponentManager()
  : dataPtr(new EntityComponentManagerPrivate)
{
  this->Registry().storage<NewEntity>();
  this->Registry().storage<RemoveEntity>();
  this->Registry().storage<ModifiedComponent>();
  this->Registry().storage<PinnedEntity>();
  this->Registry().storage<Children>();
  this->Registry().storage<OneTimeChangedComponents>();
  this->Registry().storage<PeriodicChangedComponents>();
  this->Registry().storage<RemovedComponents>();

  // No replace hooks since we have no public API to replace components
  this->Registry().on_construct<components::ParentEntity>()
    .connect<&OnParentEntityConstruct>();
  this->Registry().on_destroy<components::ParentEntity>()
    .connect<&OnParentEntityDestroy>();
}

//////////////////////////////////////////////////
EntityComponentManager::~EntityComponentManager() = default;

//////////////////////////////////////////////////
void EntityComponentManagerPrivate::CopyFrom(
    const EntityComponentManagerPrivate &_from)
{
  this->registry.clear();

  const auto entityView = _from.registry.view<const Entity>();
  // Create all entities first so the Children update component hook doesn't
  // fail if an entity was not created yet.
  for (const auto e : entityView)
  {
    std::ignore = this->registry.create(e);
  }

  for (const auto e : entityView)
  {
    this->CopyComponents(e, _from.registry);
  }
  this->entityCount = _from.entityCount;
  // Not copying maps related to cloning since they are transient variables
  // that are used as return values of some member functions.
}

//////////////////////////////////////////////////
size_t EntityComponentManager::EntityCount() const
{
  return this->Registry().view<Entity>().size();
}

/////////////////////////////////////////////////
bool EntityComponentManagerPrivate::EntitySlotInUse(const Entity _entity) const
{
  using Traits = entt::entt_traits<Entity>;
  const auto *entities = this->registry.storage<Entity>();
  if (!entities)
  {
    return false;
  }

  const auto curr = Traits::construct(
      Traits::to_entity(_entity), entities->current(_entity));
  return curr != entt::tombstone &&
         entities->index(curr) < entities->free_list();
}

/////////////////////////////////////////////////
Entity EntityComponentManager::CreateEntity()
{
  const Entity nextBase =
      (this->dataPtr->entityCount >= kMaxEntityId) ?
      0u : this->dataPtr->entityCount;
  const Entity firstCandidate = nextBase + 1u;
  Entity candidate = firstCandidate;

  while (this->dataPtr->EntitySlotInUse(candidate))
  {
    candidate = (candidate >= kMaxEntityId) ? 1u : (candidate + 1u);
    if (candidate == firstCandidate)
    {
      gzerr << "Reached maximum number of entities." << std::endl;
      return kNullEntity;
    }
  }

  this->dataPtr->entityCount = candidate;
  return this->dataPtr->CreateEntityImplementation(candidate);
}

/////////////////////////////////////////////////
Entity EntityComponentManagerPrivate::CreateEntityImplementation(Entity _entity)
{
  GZ_PROFILE("EntityComponentManager::CreateEntityImplementation");
  if (_entity == kNullEntity || _entity == entt::null ||
      _entity == entt::tombstone)
  {
    gzerr << "Cannot create invalid entity [" << _entity << "]." << std::endl;
    return kNullEntity;
  }

  if (this->EntitySlotInUse(_entity))
  {
    gzerr << "Cannot create entity [" << _entity
          << "] because its entity slot is already in use." << std::endl;
    return kNullEntity;
  }

  const auto e = this->registry.create(_entity);
  this->registry.emplace<NewEntity>(e);
  return e;
}

/////////////////////////////////////////////////
Entity EntityComponentManager::Clone(Entity _entity, Entity _parent,
    const std::string &_name, bool _allowRename)
{
  return this->Clone(_entity, _parent, _name, _allowRename, "");
}

/////////////////////////////////////////////////
Entity EntityComponentManager::Clone(Entity _entity, Entity _parent,
    const std::string &_name, bool _allowRename, const std::string &_namespace)
{
  // Clear maps so they're populated for the entity being cloned
  this->dataPtr->oldToClonedCanonicalLink.clear();
  this->dataPtr->oldModelCanonicalLink.clear();
  this->dataPtr->originalToClonedLink.clear();
  this->dataPtr->clonedToOriginalJointLinks.clear();

  auto clonedEntity =
    this->CloneImpl(_entity, _parent, _name, _allowRename, _namespace);

  if (kNullEntity != clonedEntity)
  {
    // make sure that cloned models have their canonical link updated to the
    // cloned canonical link
    for (const auto &[clonedModel, oldCanonicalLink] :
         this->dataPtr->oldModelCanonicalLink)
    {
      auto iter = this->dataPtr->oldToClonedCanonicalLink.find(
          oldCanonicalLink);
      if (iter == this->dataPtr->oldToClonedCanonicalLink.end())
      {
        gzerr << "Error: attempted to clone model(s) with canonical link(s), "
          << "but entity [" << oldCanonicalLink << "] was not cloned as a "
          << "canonical link." << std::endl;
        continue;
      }
      const auto clonedCanonicalLink = iter->second;
      this->SetComponentData<components::ModelCanonicalLink>(clonedModel,
          clonedCanonicalLink);
    }

    // make sure that cloned joints have their parent/child links
    // updated to the cloned parent/child links
    for (const auto &[clonedJoint, originalJointLinks] :
        this->dataPtr->clonedToOriginalJointLinks)
    {
      auto originalParentLink = originalJointLinks.first;
      if (!this->dataPtr->ClonedJointLinkName<components::ParentLinkName>(
            clonedJoint, originalParentLink, this))
      {
        gzerr << "Error updating the cloned parent link name for cloned "
               << "joint [" << clonedJoint << "]\n";
        continue;
      }

      auto originalChildLink = originalJointLinks.second;
      if (!this->dataPtr->ClonedJointLinkName<components::ChildLinkName>(
            clonedJoint, originalChildLink, this))
      {
        gzerr << "Error updating the cloned child link name for cloned "
               << "joint [" << clonedJoint << "]\n";
        continue;
      }
    }
  }

  return clonedEntity;
}

/////////////////////////////////////////////////
Entity EntityComponentManager::CloneImpl(Entity _entity, Entity _parent,
    const std::string &_name, bool _allowRename, const std::string &_namespace)
{
  auto uniqueNameGenerated = false;

  // Before cloning, we should make sure that:
  //  1. The entity to be cloned exists
  //  2. We can generate a unique name for the cloned entity
  if (!this->HasEntity(_entity))
  {
    gzerr << "Requested to clone entity [" << _entity
      << "], but this entity does not exist." << std::endl;
    return kNullEntity;
  }
  else if (!_name.empty() && !_allowRename)
  {
    // Get the entity's original parent. This is used to make sure we get
    // the correct entity. For example, two different models may have a
    // child with the name "link".
    auto origParentComp =
        this->Component<components::ParentEntity>(_entity);

    // If there is an entity with the same name and user indicated renaming is
    // not allowed then return null entity.
    // If the entity or one of its ancestor has a Recreate component then carry
    // on since the ECM is supposed to create a new entity with the same name.
    Entity ent = this->EntityByComponents(components::Name(_name),
        components::ParentEntity(origParentComp->Data()));

    bool hasRecreateComp = false;
    Entity recreateEnt = ent;
    while (recreateEnt != kNullEntity && !hasRecreateComp)
    {
      hasRecreateComp = this->Component<components::Recreate>(recreateEnt) !=
        nullptr;
      auto parentComp = this->Component<components::ParentEntity>(recreateEnt);
      recreateEnt = parentComp ? parentComp->Data() : kNullEntity;
    }

    if (kNullEntity != ent && !hasRecreateComp)
    {
      gzerr << "Requested to clone entity [" << _entity
        << "] with a name of [" << _name << "], but another entity already "
        << "has this name." << std::endl;
      return kNullEntity;
    }
    uniqueNameGenerated = true;
  }

  auto clonedEntity = this->CreateEntity();

  if (_parent != kNullEntity)
  {
    this->SetParentEntity(clonedEntity, _parent);
  }

  // make sure that the cloned entity has a unique name
  auto clonedName = _name;
  if (!uniqueNameGenerated)
  {
    if (clonedName.empty())
    {
      auto originalNameComp = this->Component<components::Name>(_entity);
      clonedName =
        originalNameComp ? originalNameComp->Data() : "cloned_entity";
    }
    uint64_t suffix = 1;
    while (kNullEntity != this->EntityByComponents(
          components::Name(clonedName + "_" + std::to_string(suffix))))
      suffix++;
    clonedName += "_" + std::to_string(suffix);
  }
  this->CreateComponent(clonedEntity, components::Name(clonedName));

  if (!_namespace.empty())
  {
    this->CreateComponent(clonedEntity, components::Namespace(_namespace));
  }
  else if (auto originalNsComp =
    this->Component<components::Namespace>(_entity))
  {
    this->CreateComponent(clonedEntity,
      components::Namespace(originalNsComp->Data()));
  }

  // copy all components from _entity to clonedEntity
  for (const auto &type : this->ComponentTypes(_entity))
  {
    // skip the Name, Namespace and ParentEntity components since those were
    // already handled above
    if ((type == components::Name::typeId) ||
        (type == components::ParentEntity::typeId) ||
        (type == components::Namespace::typeId))
      continue;

    auto originalComp = this->ComponentImplementation(_entity, type);
    auto clonedComp = originalComp->Clone();

    this->CreateComponentImplementation(clonedEntity, type, clonedComp.get());
  }

  // keep track of canonical link information (for clones of models, the cloned
  // model should not share the same canonical link as the original model)
  if (auto modelCanonLinkComp =
      this->Component<components::ModelCanonicalLink>(clonedEntity))
  {
    // we're cloning a model, so we map the cloned model to the original
    // model's canonical link
    this->dataPtr->oldModelCanonicalLink[clonedEntity] =
        modelCanonLinkComp->Data();
  }
  else if (this->Component<components::CanonicalLink>(clonedEntity))
  {
    // we're cloning a canonical link, so we map the original canonical link
    // to the cloned canonical link
    this->dataPtr->oldToClonedCanonicalLink[_entity] = clonedEntity;
  }

  // keep track of all joints and links that have been cloned so that cloned
  // joints can be updated to their cloned parent/child links
  if (this->Component<components::Joint>(clonedEntity))
  {
    // this is a joint, so we need to find the original joint's parent and child
    // link entities
    Entity originalParentLink = kNullEntity;
    Entity originalChildLink = kNullEntity;

    auto origParentComp =
        this->Component<components::ParentEntity>(_entity);

    const auto &parentName =
      this->Component<components::ParentLinkName>(_entity);
    if (parentName && origParentComp)
    {
      // Handle the case where the parent link name is the world.
      if (common::lowercase(parentName->Data()) == "world")
      {
        originalParentLink = this->Component<components::ParentEntity>(
            origParentComp->Data())->Data();
      }
      else
      {
        originalParentLink =
          this->EntityByComponents<components::Name, components::ParentEntity>(
              components::Name(parentName->Data()),
              components::ParentEntity(origParentComp->Data()));
      }
    }

    const auto &childName = this->Component<components::ChildLinkName>(_entity);
    if (childName && origParentComp)
    {
      originalChildLink =
        this->EntityByComponents<components::Name, components::ParentEntity>(
          components::Name(childName->Data()),
          components::ParentEntity(origParentComp->Data()));
    }

    if (!originalParentLink || !originalChildLink)
    {
      gzerr << "The cloned joint entity [" << clonedEntity << "] was unable "
        << "to find the original joint entity's parent and/or child link.\n";
      this->RequestRemoveEntity(clonedEntity);
      return kNullEntity;
    }

    this->dataPtr->clonedToOriginalJointLinks[clonedEntity] =
      {originalParentLink, originalChildLink};
  }
  else if (this->Component<components::Link>(clonedEntity) ||
      this->Component<components::CanonicalLink>(clonedEntity))
  {
    // save a mapping between the original link and the cloned link
    this->dataPtr->originalToClonedLink[_entity] = clonedEntity;
  }

  for (const auto &childEntity :
      this->EntitiesByComponents(components::ParentEntity(_entity)))
  {
    std::string name;
    if (!_allowRename)
    {
      auto nameComp = this->Component<components::Name>(childEntity);
      if (nameComp)
      {
        name = nameComp->Data();
      }
    }
    auto clonedChild = this->CloneImpl(childEntity, clonedEntity, name,
        _allowRename);
    if (kNullEntity == clonedChild)
    {
      gzerr << "Cloning child entity [" << childEntity << "] failed.\n";
      this->RequestRemoveEntity(clonedEntity);
      return kNullEntity;
    }
  }

  return clonedEntity;
}

/////////////////////////////////////////////////
void EntityComponentManager::ClearNewlyCreatedEntities()
{
  this->Registry().clear<NewEntity>();
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasRemovedComponents() const
{
  return this->Registry().view<RemovedComponents>().size() > 0;
}

/////////////////////////////////////////////////
void EntityComponentManager::ClearRemovedComponents()
{
  this->Registry().clear<RemovedComponents>();
}

/////////////////////////////////////////////////
void EntityComponentManagerPrivate::InsertEntityRecursive(Entity _entity,
    std::unordered_set<Entity> &_set)
{
  _set.insert(_entity);
  const auto* children = this->registry.try_get<Children>(_entity);
  if (!children)
  {
    return;
  }
  for (const auto& child : children->data)
  {
    this->InsertEntityRecursive(child, _set);
  }
}

/////////////////////////////////////////////////
void EntityComponentManager::RequestRemoveEntity(Entity _entity,
    bool _recursive)
{
  if (!this->HasEntity(_entity))
    return;
  // Store the to-be-removed entities in a temporary set so we can call
  // UpdateViews on each of them
  std::unordered_set<Entity> tmpToRemoveEntities;
  if (!_recursive)
  {
    tmpToRemoveEntities.insert(_entity);
  }
  else
  {
    this->dataPtr->InsertEntityRecursive(_entity, tmpToRemoveEntities);

    // remove detachable joint entities that are connected to
    // any of the entities to be removed
    std::unordered_set<Entity> detachableJoints;
    this->Each<components::DetachableJoint>(
        [&](const Entity &_jointEntity,
            const components::DetachableJoint *_jointInfo) -> bool
        {
          Entity parentLinkEntity = _jointInfo->Data().parentLink;
          Entity childLinkEntity = _jointInfo->Data().childLink;
          if (tmpToRemoveEntities.find(parentLinkEntity) !=
              tmpToRemoveEntities.end() ||
              tmpToRemoveEntities.find(childLinkEntity) !=
              tmpToRemoveEntities.end())
            detachableJoints.insert(_jointEntity);
          return true;
        });
    tmpToRemoveEntities.insert(detachableJoints.begin(),
                               detachableJoints.end());
  }

  // Remove entities from tmpToRemoveEntities that are marked as
  // unremovable.
  const auto& storage = this->Registry().storage<PinnedEntity>();
  for (const auto& e : tmpToRemoveEntities)
  {
    if (!storage.contains(e))
    {
      // Not pinned, erase
      this->Registry().emplace_or_replace<RemoveEntity>(e);
    }
  }
}

/////////////////////////////////////////////////
void EntityComponentManager::RequestRemoveEntities()
{
  this->Registry().view<Entity>(entt::exclude<PinnedEntity>)
    .each([&](const Entity _e) {
    this->Registry().emplace_or_replace<RemoveEntity>(_e);
  });
}

/////////////////////////////////////////////////
void EntityComponentManager::ProcessRemoveEntityRequests()
{
  GZ_PROFILE("EntityComponentManager::ProcessRemoveEntityRequests");
  auto view = this->Registry().view<RemoveEntity>();
  const auto& pinnedStorage = this->Registry().storage<PinnedEntity>();
  for (auto entity : view)
  {
    if (pinnedStorage.contains(entity))
    {
      continue;
    }
    this->Registry().destroy(entity);
  }
}

/////////////////////////////////////////////////
bool EntityComponentManager::RemoveComponent(
    const Entity _entity, const ComponentTypeId &_typeId)
{
  GZ_PROFILE("EntityComponentManager::RemoveComponent");
  // Make sure the entity exists and has the component.
  if (!this->HasEntity(_entity))
    return false;

  auto* storage = this->Registry().storage(_typeId);

  if (!storage || !storage->contains(_entity))
    return false;

  storage->remove(_entity);

  auto* oneTimeChangeComp =
    this->Registry().try_get<OneTimeChangedComponents>(_entity);
  if (oneTimeChangeComp)
  {
    oneTimeChangeComp->data.erase(_typeId);
    if (oneTimeChangeComp->data.empty())
    {
      this->Registry().erase<OneTimeChangedComponents>(_entity);
    }
  }

  auto* periodicChangeComp =
    this->Registry().try_get<PeriodicChangedComponents>(_entity);
  if (periodicChangeComp)
  {
    periodicChangeComp->data.erase(_typeId);
    if (periodicChangeComp->data.empty())
    {
      this->Registry().erase<PeriodicChangedComponents>(_entity);
    }
  }

  this->dataPtr->AddModifiedComponent(_entity);

  // Add component to map of removed components
  auto& removedComp =
    this->Registry().get_or_emplace<RemovedComponents>(_entity);
  removedComp.data.insert(_typeId);
  return true;
}

/////////////////////////////////////////////////
bool EntityComponentManager::EntityHasComponentType(const Entity _entity,
    const ComponentTypeId &_typeId) const
{
  if (!this->HasEntity(_entity))
    return false;
  const auto* storage = this->Registry().storage(_typeId);
  if (storage == nullptr)
    return false;
  return storage->contains(_entity);
}

/////////////////////////////////////////////////
bool EntityComponentManager::IsMarkedForRemoval(const Entity _entity) const
{
  if (!this->HasEntity(_entity))
    return false;
  return this->Registry().any_of<RemoveEntity>(_entity);
}

/////////////////////////////////////////////////
ComponentState EntityComponentManager::ComponentState(const Entity _entity,
    const ComponentTypeId _typeId) const
{
  if (!this->HasEntity(_entity))
    return ComponentState::NoChange;

  const auto* storage = this->Registry().storage(_typeId);
  if (storage == nullptr || !storage->contains(_entity))
    return ComponentState::NoChange;

  const auto* oneTimeChangeComp =
    this->Registry().try_get<OneTimeChangedComponents>(_entity);
  if (oneTimeChangeComp &&
      oneTimeChangeComp->data.find(_typeId) != oneTimeChangeComp->data.end())
  {
    return ComponentState::OneTimeChange;
  }
  const auto* periodicChangeComp =
    this->Registry().try_get<PeriodicChangedComponents>(_entity);
  if (periodicChangeComp &&
      periodicChangeComp->data.find(_typeId) != periodicChangeComp->data.end())
  {
    return ComponentState::PeriodicChange;
  }

  return ComponentState::NoChange;
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasNewEntities() const
{
  return this->Registry().view<NewEntity>().size() > 0;
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasEntitiesMarkedForRemoval() const
{
  return this->Registry().view<RemoveEntity>().size() > 0;
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasOneTimeComponentChanges() const
{
  return this->Registry().view<OneTimeChangedComponents>().size() > 0;
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasPeriodicComponentChanges() const
{
  return this->Registry().view<PeriodicChangedComponents>().size() > 0;
}

/////////////////////////////////////////////////
std::unordered_set<ComponentTypeId>
    EntityComponentManager::ComponentTypesWithPeriodicChanges() const
{
  std::unordered_set<ComponentTypeId> periodicComponents;
  this->Registry().view<PeriodicChangedComponents>()
    .each([&periodicComponents](const PeriodicChangedComponents& changes) {
    for (const auto& typeId : changes.data)
    {
      periodicComponents.insert(typeId);
    }
  });
  return periodicComponents;
}

/////////////////////////////////////////////////
void EntityComponentManager::UpdatePeriodicChangeCache(
  std::unordered_map<ComponentTypeId,
  std::unordered_set<Entity>> &_changes) const
{
  // Get all changes
  this->Registry().view<PeriodicChangedComponents>()
    .each([&_changes](const Entity& e, const PeriodicChangedComponents& c) {
    for (const auto& typeId : c.data)
    {
      _changes[typeId].insert(e);
    }
  });

  this->Registry().view<RemovedComponents>()
    .each([&_changes](const Entity& e, const RemovedComponents& removed) {
    for (const auto& typeId : removed.data)
    {
      _changes[typeId].erase(e);
    }
  });

  // Get all removed entities
  this->Registry().view<const RemoveEntity>()
    .each([this, &_changes](const Entity e) {
    for (auto components = _changes.begin();
      components != _changes.end(); components++) {
      // Its ok to leave component entries empty, the serialization
      // code will simply ignore it. In any case the number of components
      // is limited, so this cache will never grow too large.
      components->second.erase(e);
    }
  });
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasEntity(const Entity _entity) const
{
  return this->Registry().valid(_entity);
}

/////////////////////////////////////////////////
Entity EntityComponentManager::ParentEntity(const Entity _entity) const
{
  const auto* parent = this->Component<components::ParentEntity>(_entity);
  if (!parent)
    return kNullEntity;
  return parent->Data();
}

/////////////////////////////////////////////////
bool EntityComponentManager::SetParentEntity(const Entity _child,
    const Entity _parent)
{
  // Validate input, child must exist and parent must either be kNullEntity
  // (in which case we remove the parent) or a valid entity to set.
  if (!this->HasEntity(_child))
    return false;
  if (_parent != kNullEntity && !this->HasEntity(_parent))
    return false;

  // Component creation and deletion take care of updating the graph
  this->RemoveComponent<components::ParentEntity>(_child);
  if (_parent == kNullEntity)
  {
    return true;
  }
  this->CreateComponent(_child, components::ParentEntity(_parent));
  return true;
}

/////////////////////////////////////////////////
components::BaseComponent *
EntityComponentManager::CreateComponentImplementation(
    const Entity _entity, const ComponentTypeId _componentTypeId,
    const components::BaseComponent *_data)
{
  // make sure the entity exists
  if (!this->HasEntity(_entity))
  {
    gzerr << "Trying to create a component of type [" << _componentTypeId
      << "] attached to entity [" << _entity << "], but this entity does not "
      << "exist. This create component request will be ignored." << std::endl;
    return nullptr;
  }

  auto* storage = this->Registry().storage(_componentTypeId);

  // if this is the first time this component type is being created, make sure
  // the component type to be created is valid
  if (storage == nullptr)
  {
    storage = components::Factory::Instance()->RegisterToEntt(
        this->Registry(), _componentTypeId);
    if (storage == nullptr)
    {
      gzerr << "Failed to create component of type [" << _componentTypeId
             << "] for entity [" << _entity
             << "]. Type has not been properly registered." << std::endl;
      return nullptr;
    }
  }

  // If component already exists, remove it first
  if (storage->contains(_entity))
  {
    storage->remove(_entity);
  }

  if (storage->push(_entity, _data) == storage->end())
  {
    gzwarn << "Failed syncing component with id " << _componentTypeId
      << " for entity " << _entity << ". This should not happen" << std::endl;
    return nullptr;
  }

  this->SetChanged(_entity, _componentTypeId, ComponentState::OneTimeChange);

  return static_cast<components::BaseComponent *>(storage->value(_entity));
}

/////////////////////////////////////////////////
bool EntityComponentManager::EntityMatches(Entity _entity,
    const std::set<ComponentTypeId> &_types) const
{
  if (!this->HasEntity(_entity))
    return false;

  // \todo(nkoenig) The performance of this could be improved.
  // It might be possible to create bitmask for component sets.
  // Fixing this might not be high priority, unless we expect frequent
  // creation of entities and/or queries.
  for (const ComponentTypeId &type : _types)
  {
    const auto* storage = this->Registry().storage(type);
    if (!storage || !storage->contains(_entity))
      return false;
  }

  return true;
}

/////////////////////////////////////////////////
const components::BaseComponent
    *EntityComponentManager::ComponentImplementation(
    const Entity _entity, const ComponentTypeId _type) const
{
  GZ_PROFILE("EntityComponentManager::ComponentImplementation");

  const auto* storage = this->Registry().storage(_type);
  if (!storage || !storage->contains(_entity))
    return nullptr;

  // TODO(luca) Document why this is safe
  return static_cast<const components::BaseComponent*>(storage->value(_entity));
}

/////////////////////////////////////////////////
components::BaseComponent *EntityComponentManager::ComponentImplementation(
    const Entity _entity, const ComponentTypeId _type)
{
  // Call the const version of the function
  return const_cast<components::BaseComponent *>(
      static_cast<const EntityComponentManager &>(
      *this).ComponentImplementation(_entity, _type));
}

namespace
{
  /// \brief Shared implementation of the runtime-typed Each / EachNew /
  /// EachRemoved queries.
  /// \tparam TagType Scope of the query: `void` for every entity, or a
  /// marker component type (NewEntity, RemoveEntity) to restrict the query
  /// to entities carrying that marker.
  /// \param[in] _registry Registry to query.
  /// \param[in] _types Component types every matched entity must have.
  /// \param[in] _f Callback invoked once per matching entity. Returning
  /// false stops the iteration.
  /// \return True if all ids in _types are registered component types,
  /// false otherwise.
  template <typename TagType, typename RegistryT, typename FuncT>
  bool EachRuntimeImpl(const RegistryT &_registry,
                       const std::vector<ComponentTypeId> &_types,
                       const FuncT &_f)
  {
    // The sparse set type must be deduced from the registry. The ECM uses
    // basic_registry<Entity> with Entity = uint64_t, whose storage type is
    // not entt::sparse_set (which is basic_sparse_set<entt::entity>).
    using ConstSparseSet =
        std::remove_pointer_t<decltype(_registry.storage(0u))>;
    using ConstRuntimeView =
        entt::basic_runtime_view<ConstSparseSet,
                                 std::allocator<ConstSparseSet *>>;

    for (const auto typeId : _types)
    {
      // Reject ids that do not name a registered component. The ECM stores
      // its internal book-keeping types (NewEntity, RemoveEntity, Children,
      // ...) in the same registry, and therefore the same id space, as
      // components. Those types do not derive from BaseComponent, so
      // static_cast-ing their storage values below would be undefined
      // behaviour. This is the same guard ComponentTypes() applies, and it
      // cannot reject a legitimate component: every component storage is
      // created through Factory::RegisterToEntt.
      if (!components::Factory::Instance()->HasType(typeId))
      {
        gzerr << "Cannot iterate over component type [" << typeId
              << "]: it is not a registered component type.\n";
        return false;
      }
    }

    const ConstSparseSet *tagStorage = nullptr;
    if constexpr (!std::is_same_v<TagType, void>)
    {
      tagStorage = _registry.template storage<TagType>();
      if (!tagStorage || tagStorage->empty())
        return true;
    }

    // 0-type query: every entity in scope, with no components.
    if (_types.empty())
    {
      const std::vector<const components::BaseComponent *> none;
      if constexpr (std::is_same_v<TagType, void>)
      {
        for (const auto entity : _registry.template view<Entity>())
        {
          if (!_f(entity, none))
            return true;
        }
      }
      else
      {
        for (const auto entity : *tagStorage)
        {
          if (!_f(entity, none))
            return true;
        }
      }
      return true;
    }

    ConstRuntimeView view;
    if constexpr (!std::is_same_v<TagType, void>)
    {
      view.iterate(*tagStorage);
    }

    std::vector<const ConstSparseSet *> storages;
    storages.reserve(_types.size());
    for (const auto typeId : _types)
    {
      const auto *storage = _registry.storage(typeId);

      // A missing or empty pool means no entity can satisfy the query, since
      // a match requires every requested component.
      if (!storage || storage->empty())
        return true;

      view.iterate(*storage);
      storages.push_back(storage);
    }

    // Reused across iterations -- no per-entity allocation.
    std::vector<const components::BaseComponent *> comps(
        _types.size(), nullptr);
    for (const auto entity : view)
    {
      for (size_t i = 0; i < storages.size(); ++i)
      {
        // Safe for the same reason as in ComponentImplementation: every
        // component derives publicly and non-virtually from BaseComponent,
        // and the guard above established that each type really is a
        // component. The runtime view already guarantees membership, so no
        // contains() check is needed here.
        comps[i] = static_cast<const components::BaseComponent *>(
            storages[i]->value(entity));
      }
      if (!_f(entity, comps))
        return true;
    }
    return true;
  }
}  // namespace

/////////////////////////////////////////////////
bool EntityComponentManager::Each(
    const std::vector<ComponentTypeId> &_types,
    const std::function<bool(Entity,
        const std::vector<const components::BaseComponent *> &)> &_f) const
{
  GZ_PROFILE("EntityComponentManager::Each(runtime)");
  return EachRuntimeImpl<void>(this->Registry(), _types, _f);
}

/////////////////////////////////////////////////
bool EntityComponentManager::EachNew(
    const std::vector<ComponentTypeId> &_types,
    const std::function<bool(Entity,
        const std::vector<const components::BaseComponent *> &)> &_f) const
{
  GZ_PROFILE("EntityComponentManager::EachNew(runtime)");
  return EachRuntimeImpl<NewEntity>(this->Registry(), _types, _f);
}

/////////////////////////////////////////////////
bool EntityComponentManager::EachRemoved(
    const std::vector<ComponentTypeId> &_types,
    const std::function<bool(Entity,
        const std::vector<const components::BaseComponent *> &)> &_f) const
{
  GZ_PROFILE("EntityComponentManager::EachRemoved(runtime)");
  return EachRuntimeImpl<RemoveEntity>(this->Registry(), _types, _f);
}

/////////////////////////////////////////////////
bool EntityComponentManager::HasComponentType(
    const ComponentTypeId _typeId) const
{
  const auto* storage = this->Registry().storage(_typeId);
  return storage != nullptr && !storage->empty();
}

//////////////////////////////////////////////////
EntityGraph EntityComponentManager::Entities() const
{
  EntityGraph entitiesGraph;
  this->Registry().view<Entity>().each([&](const Entity& e) {
    entitiesGraph.AddVertex(std::to_string(e), e, e);
  });
  this->Each<components::ParentEntity>(
      [&](const Entity _entity, const components::ParentEntity *_parent)
      {
        if (_parent->Data() != kNullEntity)
        {
          entitiesGraph.AddEdge({_parent->Data(), _entity}, true);
        }
        return true;
      });
  return entitiesGraph;
}

//////////////////////////////////////////////////
std::vector<Entity> EntityComponentManager::EntitiesVector() const
{
  const auto view = this->Registry().view<Entity>();
  return {view.begin(), view.end()};
}

//////////////////////////////////////////////////
void EntityComponentManagerPrivate::SetRemovedComponentsMsgs(Entity &_entity,
    msgs::SerializedEntity *_entityMsg,
    const std::unordered_set<ComponentTypeId> &_types)
{
  const auto* removedComps = this->registry.try_get<RemovedComponents>(_entity);
  if (!removedComps)
    return;
  for (const auto &compType : removedComps->data)
  {
    if (!_types.empty() && _types.find(compType) == _types.end())
    {
      continue;
    }

    auto compMsg = _entityMsg->add_components();

    // Empty data is needed for the component to be processed afterwards
    compMsg->set_component(" ");
    compMsg->set_type(compType);
    compMsg->set_remove(true);
  }
}

//////////////////////////////////////////////////
void EntityComponentManagerPrivate::SetRemovedComponentsMsgs(Entity &_entity,
    msgs::SerializedStateMap &_msg,
    const std::unordered_set<ComponentTypeId> &_types)
{
  const auto* removedComps = this->registry.try_get<RemovedComponents>(_entity);
  if (!removedComps || removedComps->data.empty())
    return;

  // The message need not necessarily contain the entity initially. For
  // instance, when AddEntityToMessage() calls this function, the entity may
  // have some removed components but none that changed,
  // so the entity may not have been added to the message beforehand.
  auto entIter = _msg.mutable_entities()->find(_entity);
  if (entIter == _msg.mutable_entities()->end())
  {
    msgs::SerializedEntityMap ent;
    ent.set_id(_entity);
    entIter =
      (_msg.mutable_entities())->insert({static_cast<uint64_t>(_entity), ent})
      .first;
  }

  for (const auto &compType : removedComps->data)
  {
    if (!_types.empty() && _types.find(compType) == _types.end())
    {
      continue;
    }

    msgs::SerializedComponent compMsg;

    // Empty data is needed for the component to be processed afterwards
    compMsg.set_component(" ");
    compMsg.set_type(compType);
    compMsg.set_remove(true);

    (*(entIter->second.mutable_components()))[
      static_cast<int64_t>(compType)] = compMsg;
  }
}

//////////////////////////////////////////////////
void EntityComponentManager::AddEntityToMessage(msgs::SerializedState &_msg,
    Entity _entity, const std::unordered_set<ComponentTypeId> &_types) const
{
  auto entityMsg = _msg.add_entities();
  entityMsg->set_id(_entity);

  if (this->Registry().any_of<RemoveEntity>(_entity))
  {
    entityMsg->set_remove(true);
  }

  for (const auto& type : this->ComponentTypes(_entity)) {
    if (!_types.empty() && _types.find(type) == _types.end())
    {
      continue;
    }

    const components::BaseComponent *compBase =
      this->ComponentImplementation(_entity, type);

    auto compMsg = entityMsg->add_components();
    compMsg->set_type(compBase->TypeId());

    std::ostringstream ostr;
    compBase->Serialize(ostr);

    compMsg->set_component(ostr.str());
  }

  // Add a component to the message and set it to be removed if the component
  // exists in the removedComponents map.
  this->dataPtr->SetRemovedComponentsMsgs(_entity, entityMsg, _types);
}

//////////////////////////////////////////////////
void EntityComponentManager::AddEntityToMessage(msgs::SerializedStateMap &_msg,
    Entity _entity, const std::unordered_set<ComponentTypeId> &_types,
    bool _full) const
{
  if (!this->HasEntity(_entity))
    return;

  // Set the default entity iterator to the end. This will allow us to know
  // if the entity has been added to the message.
  auto entIter = _msg.mutable_entities()->end();
  // Add an entity to the message and set it to be removed if the entity
  // exists in the toRemoveEntities list.
  if (this->Registry().any_of<RemoveEntity>(_entity))
  {
    // Find the entity in the message, and add if not present.
    entIter = _msg.mutable_entities()->find(_entity);
    if (entIter == _msg.mutable_entities()->end())
    {
      msgs::SerializedEntityMap ent;
      ent.set_id(_entity);
      (*_msg.mutable_entities())[static_cast<uint64_t>(_entity)] = ent;
      entIter = _msg.mutable_entities()->find(_entity);
    }

    entIter->second.set_remove(true);
  }

  // Insert all of the entity's components if the passed in types
  // set is empty
  for (const auto& type : this->ComponentTypes(_entity)) {
    if (!_types.empty() && _types.find(type) == _types.end())
    {
      continue;
    }


    const components::BaseComponent *compBase =
      this->ComponentImplementation(_entity, type);

    // If not sending full state, skip unchanged components
    if (!_full)
    {
      bool noChange = true;

      // see if the entity has a component of this particular type marked as a
      // one time change
      const auto* oneTimeChange =
        this->Registry().try_get<OneTimeChangedComponents>(_entity);
      if (oneTimeChange &&
          oneTimeChange->data.find(type) != oneTimeChange->data.end())
      {
        noChange = false;
      }

      if (noChange)
      {
        const auto* periodicChange =
          this->Registry().try_get<PeriodicChangedComponents>(_entity);
        if (periodicChange &&
            periodicChange->data.find(type) != periodicChange->data.end())
        {
          noChange = false;
        }
      }

      if (noChange)
        continue;

    }

    /// Find the entity in the message, if not already found.
    /// Add the entity to the message, if not already added.
    if (entIter == _msg.mutable_entities()->end())
    {
      entIter = _msg.mutable_entities()->find(_entity);
      if (entIter == _msg.mutable_entities()->end())
      {
        msgs::SerializedEntityMap ent;
        ent.set_id(_entity);
        (*_msg.mutable_entities())[static_cast<uint64_t>(_entity)] = ent;
        entIter = _msg.mutable_entities()->find(_entity);
      }
    }

    auto compIter = entIter->second.mutable_components()->find(type);
    // Find the component in the message, and add the component to the
    // message if it's not present.
    if (compIter == entIter->second.mutable_components()->end())
    {
      msgs::SerializedComponent cmp;
      cmp.set_type(compBase->TypeId());
      (*(entIter->second.mutable_components()))[
        static_cast<int64_t>(type)] = cmp;
      compIter = entIter->second.mutable_components()->find(type);
    }

    // Serialize and store the message
    std::ostringstream ostr;
    compBase->Serialize(ostr);
    compIter->second.set_component(ostr.str());
  }

  // Add a component to the message and set it to be removed if the component
  // exists in the removedComponents map.
  this->dataPtr->SetRemovedComponentsMsgs(_entity, _msg, _types);
}

//////////////////////////////////////////////////
msgs::SerializedState EntityComponentManager::ChangedState() const
{
  msgs::SerializedState stateMsg;

  // New entities
  this->EachNew([this, &stateMsg](const Entity &e) {
    this->AddEntityToMessage(stateMsg, e);
    return true;
  });
  this->EachRemoved([this, &stateMsg](const Entity &e) {
    this->AddEntityToMessage(stateMsg, e);
    return true;
  });
  this->Registry()
    .view<const ModifiedComponent>(entt::exclude<NewEntity, RemoveEntity>)
    .each([this, &stateMsg](const Entity& e) {
      this->AddEntityToMessage(stateMsg, e);
  });
  return stateMsg;
}

//////////////////////////////////////////////////
void EntityComponentManager::ChangedState(
    msgs::SerializedStateMap &_state) const
{
  // New entities
  this->EachNew([this, &_state](const Entity &e) {
    this->AddEntityToMessage(_state, e);
    return true;
  });
  this->EachRemoved([this, &_state](const Entity &e) {
    this->AddEntityToMessage(_state, e);
    return true;
  });
  this->Registry()
    .view<const ModifiedComponent>(entt::exclude<NewEntity, RemoveEntity>)
    .each([this, &_state](const Entity& e) {
      this->AddEntityToMessage(_state, e);
  });
}

//////////////////////////////////////////////////
msgs::SerializedState EntityComponentManager::State(
    const std::unordered_set<Entity> &_entities,
    const std::unordered_set<ComponentTypeId> &_types) const
{
  msgs::SerializedState stateMsg;
  this->Registry().view<const Entity>()
    .each([this, &_entities, &stateMsg, &_types](const Entity& e) {
    if (_entities.empty() || _entities.find(e) != _entities.end())
    {
      this->AddEntityToMessage(stateMsg, e, _types);
    }
  });

  return stateMsg;
}

//////////////////////////////////////////////////
void EntityComponentManager::State(
    msgs::SerializedStateMap  &_state,
    const std::unordered_set<Entity> &_entities,
    const std::unordered_set<ComponentTypeId> &_types,
    bool _full) const
{
  this->Registry().view<Entity>().each([&](const Entity& e) {
    if (_entities.empty() || _entities.find(e) != _entities.end())
    {
      this->AddEntityToMessage(_state, e, _types, _full);
    }
  });
}

//////////////////////////////////////////////////
void EntityComponentManager::PeriodicStateFromCache(
  msgs::SerializedStateMap &_state,
  const std::unordered_map<ComponentTypeId,
    std::unordered_set<Entity>> &_cache) const
{
  for (auto &[typeId, entities] : _cache) {
    // Serialize components that have changed
    for (auto &entity : entities) {
      // Add entity to message if it does not exist
      auto entIter = _state.mutable_entities()->find(entity);
      if (entIter == _state.mutable_entities()->end())
      {
        msgs::SerializedEntityMap ent;
        ent.set_id(entity);
        (*_state.mutable_entities())[static_cast<uint64_t>(entity)] = ent;
        entIter = _state.mutable_entities()->find(entity);
      }

      // Find the component in the message
      auto compIter = entIter->second.mutable_components()->find(typeId);
      if (compIter != entIter->second.mutable_components()->end())
      {
        // If the component is present we don't need to update it.
        continue;
      }

      const components::BaseComponent *comp =
        this->ComponentImplementation(entity, typeId);

      if (!comp)
      {
        gzwarn << "Attempted to add component with id " << typeId <<
               " to entity " << entity << " but the component was not found" <<
               std::endl;
        continue;
      }

      // Add the component to the message
      msgs::SerializedComponent cmp;
      cmp.set_type(comp->TypeId());
      std::ostringstream ostr;
      comp->Serialize(ostr);
      cmp.set_component(ostr.str());
      (*(entIter->second.mutable_components()))[
      static_cast<int64_t>(typeId)] = cmp;
    }
  }
}

//////////////////////////////////////////////////
void EntityComponentManager::SetState(
    const msgs::SerializedState &_stateMsg)
{
  GZ_PROFILE("EntityComponentManager::SetState Non-map");
  // Create / remove / update entities
  for (int e = 0; e < _stateMsg.entities_size(); ++e)
  {
    const auto &entityMsg = _stateMsg.entities(e);

    Entity entity{entityMsg.id()};
    if (entity == kNullEntity)
    {
      gzerr << "Cannot set state for kNullEntity." << std::endl;
      continue;
    }

    // Remove entity
    if (entityMsg.remove())
    {
      this->RequestRemoveEntity(entity);
      continue;
    }

    // Create entity if it doesn't exist
    if (!this->HasEntity(entity))
    {
      this->dataPtr->CreateEntityImplementation(entity);
    }
  }

  // Create / remove / update components
  for (int e = 0; e < _stateMsg.entities_size(); ++e)
  {
    const auto &entityMsg = _stateMsg.entities(e);

    Entity entity{entityMsg.id()};

    if (entityMsg.remove() || !this->HasEntity(entity))
    {
      continue;
    }

    for (int c = 0; c < entityMsg.components_size(); ++c)
    {
      const auto &compMsg = entityMsg.components(c);

      // Skip if component not set. Note that this will also skip components
      // setting an empty value.
      if (compMsg.component().empty())
      {
        continue;
      }

      auto type = compMsg.type();

      // Components which haven't been registered in this process, such as 3rd
      // party components streamed to other secondaries and the GUI.
      if (!components::Factory::Instance()->HasType(type))
      {
        static std::unordered_set<unsigned int> printedComps;
        if (printedComps.find(type) == printedComps.end())
        {
          printedComps.insert(type);
          gzwarn << "Component type [" << type << "] has not been "
                  << "registered in this process, so it can't be deserialized."
                  << std::endl;
        }
        continue;
      }

      // Remove component
      if (compMsg.remove())
      {
        this->RemoveComponent(entity, type);
        continue;
      }

      // Get Component
      auto comp = this->ComponentImplementation(entity, type);
      std::istringstream istr(compMsg.component());

      // Create if new
      if (nullptr == comp)
      {
        auto newComp = components::Factory::Instance()->New(type);
        if (nullptr == newComp)
        {
          gzerr << "Failed to create component type ["
            << compMsg.type() << "]" << std::endl;
          continue;
        }
        newComp->Deserialize(istr);

        this->CreateComponentImplementation(entity, type, newComp.get());
      }
      else
      {
        // Update component value
        comp->Deserialize(istr);
        this->dataPtr->AddModifiedComponent(entity);
      }
    }
  }
}

//////////////////////////////////////////////////
void EntityComponentManager::SetState(
    const msgs::SerializedStateMap &_stateMsg)
{
  GZ_PROFILE("EntityComponentManager::SetState Map");
  // Create / remove / update entities
  for (const auto &iter : _stateMsg.entities())
  {
    const auto &entityMsg = iter.second;

    Entity entity{entityMsg.id()};
    if (entity == kNullEntity)
    {
      gzerr << "Cannot set state for kNullEntity." << std::endl;
      continue;
    }

    // Remove entity
    if (entityMsg.remove())
    {
      this->RequestRemoveEntity(entity);
      continue;
    }

    // Create entity if it doesn't exist
    if (!this->HasEntity(entity))
    {
      this->dataPtr->CreateEntityImplementation(entity);
    }
  }

  // Create / remove / update components
  for (const auto &iter : _stateMsg.entities())
  {
    const auto &entityMsg = iter.second;

    Entity entity{entityMsg.id()};

    if (entityMsg.remove() || !this->HasEntity(entity))
    {
      continue;
    }

    for (const auto &compIter : iter.second.components())
    {
      const auto &compMsg = compIter.second;

      uint64_t type = compMsg.type();

      // Components which haven't been registered in this process, such as 3rd
      // party components streamed to other secondaries and the GUI.
      if (!components::Factory::Instance()->HasType(type))
      {
        static std::unordered_set<unsigned int> printedComps;
        if (printedComps.find(type) == printedComps.end())
        {
          printedComps.insert(type);
          gzwarn << "Component type [" << type << "] has not been "
                  << "registered in this process, so it can't be deserialized."
                  << std::endl;
        }
        continue;
      }

      // Remove component
      if (compMsg.remove())
      {
        this->RemoveComponent(entity, compIter.first);
        continue;
      }

      // Get Component
      components::BaseComponent *comp =
        this->ComponentImplementation(entity, compIter.first);
      std::istringstream istr(compMsg.component());

      // Create if new
      if (nullptr == comp)
      {
        auto newComp = components::Factory::Instance()->New(compMsg.type());
        if (nullptr == newComp)
        {
          gzerr << "Failed to create component of type [" << compMsg.type()
            << "]" << std::endl;
          continue;
        }
        newComp->Deserialize(istr);

        this->CreateComponentImplementation(
          entity, compMsg.type(), newComp.get());
      }
      else
      {
        // Update if existing
        comp->Deserialize(istr);
        this->SetChanged(entity, compIter.first,
            _stateMsg.has_one_time_component_changes() ?
            ComponentState::OneTimeChange :
            ComponentState::PeriodicChange);
      }
    }
  }
}

//////////////////////////////////////////////////
std::unordered_set<Entity> EntityComponentManager::Descendants(Entity _entity)
    const
{
  std::unordered_set<Entity> descendants;

  if (!this->HasEntity(_entity))
    return descendants;

  this->dataPtr->InsertEntityRecursive(_entity, descendants);
  return descendants;
}

//////////////////////////////////////////////////
void EntityComponentManager::SetAllComponentsUnchanged()
{
  this->Registry().clear<PeriodicChangedComponents>();
  this->Registry().clear<OneTimeChangedComponents>();
  this->Registry().clear<ModifiedComponent>();
}

/////////////////////////////////////////////////
void EntityComponentManager::SetChanged(
    const Entity _entity, const ComponentTypeId _type,
    sim::ComponentState _c)
{
  // make sure the entity has a component of type _type
  const auto* storage = this->Registry().storage(_type);
  if (storage == nullptr || !storage->contains(_entity))
    return;

  // If it was removed in this iteration, un-remove it
  auto* removedComp = this->Registry().try_get<RemovedComponents>(_entity);
  if (removedComp)
  {
    removedComp->data.erase(_type);
    if (removedComp->data.empty())
    {
      this->Registry().erase<RemovedComponents>(_entity);
    }
  }

  if (_c == ComponentState::PeriodicChange)
  {
    auto& periodicChangedComp =
      this->Registry().get_or_emplace<PeriodicChangedComponents>(_entity);
    periodicChangedComp.data.insert(_type);
    auto* oneTimeChangeComp =
      this->Registry().try_get<OneTimeChangedComponents>(_entity);
    if (oneTimeChangeComp)
    {
      oneTimeChangeComp->data.erase(_type);
      if (oneTimeChangeComp->data.empty())
      {
        this->Registry().erase<OneTimeChangedComponents>(_entity);
      }
    }
  }
  else if (_c == ComponentState::OneTimeChange)
  {
    auto* periodicChangeComp =
      this->Registry().try_get<PeriodicChangedComponents>(_entity);
    if (periodicChangeComp)
    {
      periodicChangeComp->data.erase(_type);
      if (periodicChangeComp->data.empty())
      {
        this->Registry().erase<PeriodicChangedComponents>(_entity);
      }
    }
    auto& oneTimeChangedComp =
      this->Registry().get_or_emplace<OneTimeChangedComponents>(_entity);
    oneTimeChangedComp.data.insert(_type);
  }
  else
  {
    auto* periodicChangeComp =
      this->Registry().try_get<PeriodicChangedComponents>(_entity);
    if (periodicChangeComp)
    {
      periodicChangeComp->data.erase(_type);
      if (periodicChangeComp->data.empty())
      {
        this->Registry().erase<PeriodicChangedComponents>(_entity);
      }
    }
    auto* oneTimeChangeComp =
      this->Registry().try_get<OneTimeChangedComponents>(_entity);
    if (oneTimeChangeComp)
    {
      oneTimeChangeComp->data.erase(_type);
      if (oneTimeChangeComp->data.empty())
      {
        this->Registry().erase<OneTimeChangedComponents>(_entity);
      }
    }

    // the component state is flagged as no change, so don't mark the
    // corresponding entity as one with a modified component
    return;
  }

  this->dataPtr->AddModifiedComponent(_entity);
}

/////////////////////////////////////////////////
std::unordered_set<ComponentTypeId> EntityComponentManager::ComponentTypes(
    const Entity _entity) const
{
  std::unordered_set<ComponentTypeId> result;
  auto handle = entt::basic_handle<const entt::basic_registry<Entity>>(
      this->Registry(), _entity);
  for (const auto [typeId, storage] : handle.storage())
  {
    if (!components::Factory::Instance()->HasType(typeId))
    {
      continue;
    }
    result.insert(typeId);
  }
  return result;
}

/////////////////////////////////////////////////
void EntityComponentManager::SetEntityCreateOffset(uint64_t _offset)
{
  if (_offset >= kMaxEntityId)
  {
    gzerr << "Setting an entity offset of [" << _offset
          << "] exceeds the maximum supported entity offset ["
          << kMaxEntityId - 1u << "]. Ignoring offset.\n";
    return;
  }

  if (_offset < this->dataPtr->entityCount)
  {
    gzwarn << "Setting an entity offset of [" << _offset << "] is less than "
     << "the current entity count of [" << this->dataPtr->entityCount << "]. "
     << "Incorrect behavior should be expected.\n";
  }

  this->dataPtr->entityCount = _offset;
}

/////////////////////////////////////////////////
void EntityComponentManager::LockAddingEntitiesToViews(bool) // NOLINT
{
}

/////////////////////////////////////////////////
bool EntityComponentManager::LockAddingEntitiesToViews() const
{
  return false;
}

/////////////////////////////////////////////////
void EntityComponentManagerPrivate::AddModifiedComponent(const Entity &_entity)
{
  if (this->registry.any_of<NewEntity, RemoveEntity, ModifiedComponent>(
        _entity))
  {
    // modified component is already in newlyCreatedEntities,
    // toRemoveEntities list, or already marked as modified.
    return;
  }

  this->registry.emplace<ModifiedComponent>(_entity);
}

/////////////////////////////////////////////////
void EntityComponentManagerPrivate::CopyComponents(const Entity &_entity,
    const entt::basic_registry<Entity> &_fromRegistry)
{
  auto fromHandle = entt::basic_handle<const entt::basic_registry<Entity>>(
      _fromRegistry, _entity);
  for (const auto [typeId, fromStorage] : fromHandle.storage())
  {
    auto* toStorage = this->registry.storage(typeId);
    if (!toStorage)
    {
      toStorage = components::Factory::Instance()->RegisterToEntt(
          this->registry, typeId);
    }
    if (toStorage)
    {
      if (toStorage->contains(_entity))
        toStorage->remove(_entity);
      toStorage->push(_entity, fromStorage.value(_entity));
    }
  }
}

/////////////////////////////////////////////////
template<typename ComponentTypeT>
bool EntityComponentManagerPrivate::ClonedJointLinkName(Entity _joint,
    Entity _originalLink, EntityComponentManager *_ecm)
{
  if (ComponentTypeT::typeId != components::ParentLinkName::typeId &&
      ComponentTypeT::typeId != components::ChildLinkName::typeId)
  {
    gzerr << "Template type is invalid. Must be either "
           << "components::ParentLinkName or components::ChildLinkName\n";
    return false;
  }

  Entity clonedLink = kNullEntity;


  std::string name;
  // Handle the case where the link could have been the world.
  if (_ecm->Component<components::World>(_originalLink) != nullptr)
  {
    // Use the special identifier "world".
    name = "world";
  }
  else
  {
    auto iter = this->originalToClonedLink.find(_originalLink);
    if (iter == this->originalToClonedLink.end())
    {
      gzerr << "Error: attempted to clone links, but link ["
        << _originalLink << "] was never cloned.\n";
      return false;
    }
    clonedLink = iter->second;

    auto nameComp = _ecm->Component<components::Name>(clonedLink);
    if (!nameComp)
    {
      gzerr << "Link [" << _originalLink
        << "] was cloned, but its clone has no name.\n";
      return false;
    }
    name = nameComp->Data();
  }

  _ecm->SetComponentData<ComponentTypeT>(_joint, name);
  return true;
}

/////////////////////////////////////////////////
void EntityComponentManager::PinEntity(const Entity _entity, bool _recursive)
{
  if (!this->HasEntity(_entity))
    return;
  if (_recursive)
  {
    std::unordered_set<Entity> toPin;
    this->dataPtr->InsertEntityRecursive(_entity, toPin);
    for (const auto& e : toPin) {
      this->Registry().emplace_or_replace<PinnedEntity>(e);
    }
  }
  else
  {
    this->Registry().emplace_or_replace<PinnedEntity>(_entity);
  }
}

/////////////////////////////////////////////////
void EntityComponentManager::UnpinEntity(const Entity _entity, bool _recursive)
{
  if (!this->HasEntity(_entity))
    return;
  if (_recursive)
  {
    std::unordered_set<Entity> toUnpin;
    this->dataPtr->InsertEntityRecursive(_entity,
        toUnpin);
    for (const auto& e : toUnpin) {
      this->Registry().remove<PinnedEntity>(e);
    }
  }
  else
  {
    this->Registry().remove<PinnedEntity>(_entity);
  }
}

/////////////////////////////////////////////////
void EntityComponentManager::UnpinAllEntities()
{
  this->Registry().clear<PinnedEntity>();
}

/////////////////////////////////////////////////
void EntityComponentManager::CopyFrom(const EntityComponentManager &_fromEcm)
{
  this->dataPtr->CopyFrom(*_fromEcm.dataPtr);
}

/////////////////////////////////////////////////
EntityComponentManagerDiff EntityComponentManager::ComputeEntityDiff(
    const EntityComponentManager &_other) const
{
  EntityComponentManagerDiff diff;
  _other.Registry().view<Entity>().each([&](const Entity& e) {
    if (!this->HasEntity(e))
      diff.InsertAddedEntity(e);
  });
  this->Registry().view<Entity>().each([&](const Entity& e) {
    if (!_other.HasEntity(e))
      diff.InsertRemovedEntity(e);
  });
  return diff;
}

/////////////////////////////////////////////////
void EntityComponentManager::ApplyEntityDiff(
    const EntityComponentManager &_other,
    const EntityComponentManagerDiff &_diff)
{
  std::vector<Entity> addedEntities;
  auto addMissingEntities = [&](const std::vector<Entity>& _entities)
  {
    for (const auto entity : _entities)
    {
      if (!this->HasEntity(entity))
      {
        if (entity == kNullEntity || entity == entt::null ||
            entity == entt::tombstone ||
            this->dataPtr->EntitySlotInUse(entity))
        {
          gzerr << "Cannot apply entity diff for invalid or conflicting "
                << "entity [" << entity << "]." << std::endl;
          continue;
        }
        std::ignore = this->Registry().create(entity);
        if (entity <= kMaxEntityId && entity >= this->dataPtr->entityCount)
        {
          this->dataPtr->entityCount = entity;
        }
        addedEntities.push_back(entity);
      }
    }
  };

  // Two steps, first create all entities then add the components to make
  // sure hierarchy updates don't fail because of missing parents
  addMissingEntities(_diff.AddedEntities());
  // if the entity is not in this ECM, add it before requesting for its
  // removal.
  addMissingEntities(_diff.RemovedEntities());

  for(auto entity : addedEntities)
  {
    this->dataPtr->CopyComponents(entity, _other.Registry());
  }

  for (const auto &entity : _diff.RemovedEntities())
  {
    this->RequestRemoveEntity(entity, false);
  }
}

/////////////////////////////////////////////////
void EntityComponentManager::ResetTo(const EntityComponentManager &_other)
{
  // \warning The final CopyFrom() below rebuilds the component storage, so any
  // raw component pointer obtained before this call is invalidated. Callers
  // must re-fetch components after a reset (see gazebosim/gz-sim#3635).
  auto ecmDiff = this->ComputeEntityDiff(_other);
  EntityComponentManager tmpCopy;
  tmpCopy.CopyFrom(_other);
  tmpCopy.ApplyEntityDiff(*this, ecmDiff);
  this->CopyFrom(tmpCopy);
}

/////////////////////////////////////////////////
std::optional<Entity> EntityComponentManager::EntityByName(
    const std::string &_name) const
{
  std::optional<Entity> entity;
   Entity entByName = EntityByComponents(components::Name(_name));
  if (entByName != kNullEntity)
    entity = entByName;

  return entity;
}
