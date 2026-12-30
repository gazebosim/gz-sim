/*
 * Copyright (C) 2025 Open Source Robotics Foundation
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
#include "CameraState.hh"
#include <cmath>
#include <set>
#include <gz/math/Helpers.hh>
#include <gz/sim/components/CameraFrustum.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/components/World.hh>
#include <gz/sim/components/Sensor.hh>

using namespace gz::sim;
using namespace frustum;

namespace
{
// GUI plugins run before queued entity removal is processed. Exclude
// both the selected sensor and any ancestor that is about to disappear.
std::set<Entity> PendingRemovals(const EntityComponentManager &_ecm)
{
  std::set<Entity> pending;
  if (_ecm.HasEntitiesMarkedForRemoval())
  {
    _ecm.EachRemoved<components::Name>(
        [&](Entity _id, const components::Name *)
        {
          pending.insert(_id);
          return true;
        });
  }
  return pending;
}

// A partial GUI ECM can contain a child before its parent. Do not treat
// its relative pose as a world pose, or display an origin placeholder.
bool CompleteHierarchy(const EntityComponentManager &_ecm, Entity _id,
    const std::set<Entity> &_pending)
{
  std::set<Entity> visited;
  while (_id != kNullEntity && visited.insert(_id).second)
  {
    if (_pending.count(_id) || !_ecm.HasEntity(_id) ||
        !_ecm.Component<components::Name>(_id))
      return false;
    if (_ecm.Component<components::World>(_id))
      return true;
    const auto *pose = _ecm.Component<components::Pose>(_id);
    const auto *parent = _ecm.Component<components::ParentEntity>(_id);
    if (!pose || !pose->Data().IsFinite() || !parent)
      return false;
    _id = parent->Data();
  }
  return false;
}

std::optional<Geometry> Shape(const EntityComponentManager &_ecm, Entity _id)
{
  const auto *component = _ecm.Component<components::CameraFrustum>(_id);
  if (!component)
    return {};
  return components::DecodeCameraFrustum(component->Data());
}
}

void CameraState::Refresh(const EntityComponentManager &_ecm)
{
  Catalog next;
  const auto pending = PendingRemovals(_ecm);
  std::set<std::string> ambiguous;
  const auto previous = cameras.find(selected);
  const Entity previousEntity = previous == cameras.end() ?
      kNullEntity : previous->second;
  _ecm.Each<components::Sensor, components::CameraFrustum>(
      [&](Entity id, const components::Sensor *,
          const components::CameraFrustum *)
  {
    if (CompleteHierarchy(_ecm, id, pending) && Shape(_ecm, id))
    {
      auto name = scopedName(id, _ecm, "::", false);
      if (!name.empty() && !next.emplace(name, id).second)
        ambiguous.insert(name);
    }
    return true;
  });
  // Never silently choose between indistinguishable paths.
  for (const auto &name : ambiguous)
    next.erase(name);
  cameras.swap(next);
  const auto current = cameras.find(selected);
  if (current == cameras.end() || current->second != previousEntity)
    selected.clear();
  if (firstSelection && !cameras.empty())
  {
    selected = cameras.begin()->first;
    firstSelection = false;
  }
}

std::optional<Sample> CameraState::Read(
    const EntityComponentManager &_ecm) const
{
  const auto it = cameras.find(selected);
  if (it == cameras.end())
    return {};
  const Entity id = it->second;
  if (!_ecm.Component<components::Sensor>(id) ||
      !CompleteHierarchy(_ecm, id, PendingRemovals(_ecm)) ||
      scopedName(id, _ecm, "::", false) != selected)
    return {};
  const auto g = Shape(_ecm, id);
  if (!g)
    return {};
  const auto pose = worldPose(id, _ecm);
  return pose.IsFinite() ? std::optional<Sample>(Sample{*g, pose}) :
      std::nullopt;
}
