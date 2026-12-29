/*
 * Copyright (C) 2026 Open Source Robotics Foundation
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

#include "KinematicForceTorque.hh"

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/common/Profiler.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/msgs/contact.pb.h>
#include <gz/msgs/contacts.pb.h>
#include <gz/msgs/entity.pb.h>
#include <gz/msgs/vector3d.pb.h>
#include <gz/msgs/wrench.pb.h>
#include <gz/plugin/Register.hh>
#include <sdf/Element.hh>

#include "gz/sim/Entity.hh"
#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/EventManager.hh"
#include "gz/sim/Link.hh"
#include "gz/sim/System.hh"
#include "gz/sim/Types.hh"
#include "gz/sim/Util.hh"
#include "gz/sim/components/ChildLinkName.hh"
#include "gz/sim/components/Collision.hh"
#include "gz/sim/components/ContactSensorData.hh"
#include "gz/sim/components/DetachableJoint.hh"
#include "gz/sim/components/ForceTorque.hh"
#include "gz/sim/components/Joint.hh"
#include "gz/sim/components/JointTransmittedWrench.hh"
#include "gz/sim/components/Kinematic.hh"
#include "gz/sim/components/Link.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/components/ParentLinkName.hh"
#include "gz/sim/components/Pose.hh"

using namespace gz;
using namespace sim;
using namespace systems;

namespace
{
//////////////////////////////////////////////////
template <typename T>
bool HasNewOrRemoved(const EntityComponentManager &_ecm)
{
  bool changed = false;
  _ecm.EachNew<T>([&changed](const Entity &, const T *) {
    changed = true;
    return false;
  });
  if (!changed)
  {
    _ecm.EachRemoved<T>([&changed](const Entity &, const T *) {
      changed = true;
      return false;
    });
  }
  return changed;
}

//////////////////////////////////////////////////
Entity ResolveJointLinkEntity(const std::string &_linkName,
                              Entity _jointModel,
                              const EntityComponentManager &_ecm)
{
  if (_linkName.empty() || _linkName == "world" || _jointModel == kNullEntity)
    return kNullEntity;

  for (const Entity candidate :
       entitiesFromScopedName(_linkName, _ecm, _jointModel))
  {
    if (_ecm.EntityHasComponentType(candidate, components::Link::typeId))
      return candidate;
  }
  return kNullEntity;
}

//////////////////////////////////////////////////
/// \brief Collect directed parent -> child adjacency across all structural
/// `<joint>`s and runtime `DetachableJoint`s so the entire downstream free body
/// below a force-torque sensor joint is captured.
std::unordered_map<Entity, std::vector<Entity>> CollectDownstreamLinkChildren(
    const EntityComponentManager &_ecm)
{
  std::unordered_map<Entity, std::vector<Entity>> children;
  _ecm.Each<components::Joint, components::ParentLinkName,
            components::ChildLinkName>(
      [&](const Entity &_joint, const components::Joint *,
          const components::ParentLinkName *_parentName,
          const components::ChildLinkName *_childName) -> bool
      {
        const Entity jointModel = _ecm.ParentEntity(_joint);
        const Entity parent =
            ResolveJointLinkEntity(_parentName->Data(), jointModel, _ecm);
        const Entity child =
            ResolveJointLinkEntity(_childName->Data(), jointModel, _ecm);
        if (parent != kNullEntity && child != kNullEntity)
          children[parent].push_back(child);
        return true;
      });
  _ecm.Each<components::DetachableJoint>(
      [&](const Entity &,
          const components::DetachableJoint *_component) -> bool
      {
        const auto &info = _component->Data();
        if (info.parentLink != kNullEntity && info.childLink != kNullEntity)
          children[info.parentLink].push_back(info.childLink);
        return true;
      });
  return children;
}
}  // namespace

//////////////////////////////////////////////////
void KinematicForceTorque::Configure(
    const Entity &/*_entity*/,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &/*_ecm*/,
    EventManager &/*_eventMgr*/)
{
  if (_sdf == nullptr || !_sdf->HasElement("contact_stiffness"))
    return;

  const double val = _sdf->Get<double>("contact_stiffness");
  if (!std::isfinite(val) || val <= 0.0)
  {
    gzerr << "Ignoring non-positive <contact_stiffness> value (" << val
          << ") in KinematicForceTorque plugin configuration." << std::endl;
    return;
  }
  this->contactStiffness = val;
}

//////////////////////////////////////////////////
System::PriorityType KinematicForceTorque::ConfigurePriority()
{
  // Execute after Physics::Update (kPhysicsPriority = -64) so
  // ContactSensorData is populated, and before ForceTorque::Update
  // (kPostPhysicsSensorPriority = -32) so updated JointTransmittedWrench
  // values are consumed in the same simulation step.
  return (kPhysicsPriority + kPostPhysicsSensorPriority) / 2;
}

//////////////////////////////////////////////////
void KinematicForceTorque::Update(const UpdateInfo &_info,
                                  EntityComponentManager &_ecm)
{
  GZ_PROFILE("KinematicForceTorque::Update");
  this->RefreshTopology(_ecm);
  if (_info.paused)
    return;

  // Physics::Update refreshes JointTransmittedWrench each step (e.g. with
  // gravitational/inertial joint feedback); add synthesized contact wrenches
  // onto it rather than replacing it.
  for (const auto &subtree : this->sensorSubtrees)
    this->ApplySubtreeContactWrench(subtree, _ecm);
}

//////////////////////////////////////////////////
void KinematicForceTorque::ApplySubtreeContactWrench(
    const SensorJointSubtree &_subtree,
    EntityComponentManager &_ecm) const
{
  bool haveJointPose = false;
  math::Pose3d xWJ;
  math::Vector3d fExtWorld = math::Vector3d::Zero;
  math::Vector3d tauExtWorld = math::Vector3d::Zero;

  for (const Entity monitoredCol : _subtree.collisions)
  {
    // Dynamic links already receive real contact impulses in Physics::Update;
    // only synthesize Hookean wrenches for kinematic links.
    const auto *kinematic =
        _ecm.Component<components::Kinematic>(_ecm.ParentEntity(monitoredCol));
    if (kinematic == nullptr || !kinematic->Data())
      continue;

    const auto *contactSensorData =
        _ecm.Component<components::ContactSensorData>(monitoredCol);
    if (contactSensorData == nullptr)
      continue;

    const msgs::Contacts &contactsMsg = contactSensorData->Data();
    if (contactsMsg.contact_size() == 0)
      continue;

    for (int i = 0; i < contactsMsg.contact_size(); ++i)
    {
      const msgs::Contact &contact = contactsMsg.contact(i);
      const Entity col1 = contact.collision1().id();
      const Entity col2 = contact.collision2().id();

      Entity otherCol = kNullEntity;
      double normalSign = 1.0;
      if (col1 == monitoredCol)
      {
        otherCol = col2;
      }
      else if (col2 == monitoredCol)
      {
        otherCol = col1;
        normalSign = -1.0;
      }
      else
      {
        continue;
      }

      // Internal contacts inside the downstream subtree exert equal and
      // opposite wrenches on the free body and cancel at the sensor joint.
      if (otherCol != kNullEntity &&
          std::find(_subtree.collisions.begin(), _subtree.collisions.end(),
                    otherCol) != _subtree.collisions.end())
      {
        continue;
      }

      if (!haveJointPose)
      {
        if (!_ecm.HasEntity(_subtree.childLink))
          return;
        // Match ForceTorquePrivate::Update:
        // X_WJ = worldPose(child) * Pose(joint).
        const math::Pose3d xWC = worldPose(_subtree.childLink, _ecm);
        const auto *jointPoseComp =
            _ecm.Component<components::Pose>(_subtree.joint);
        const math::Pose3d xCJ =
            (jointPoseComp != nullptr) ? jointPoseComp->Data()
                                       : math::Pose3d::Zero;
        xWJ = xWC * xCJ;
        haveJointPose = true;
      }

      const int numPoints = std::min(
          {contact.position_size(), contact.normal_size(),
           contact.depth_size()});
      math::Vector3d pairForce = math::Vector3d::Zero;
      math::Vector3d pairTorque = math::Vector3d::Zero;
      int activePoints = 0;
      for (int j = 0; j < numPoints; ++j)
      {
        const double depth = contact.depth(j);
        if (!std::isfinite(depth) || depth <= 0.0)
          continue;

        const math::Vector3d normalW =
            normalSign * msgs::Convert(contact.normal(j));
        const double normalLen = normalW.Length();
        if (!std::isfinite(normalLen) || normalLen <= 1e-12)
          continue;

        const math::Vector3d weightedNormal = (depth / normalLen) * normalW;
        pairForce += weightedNormal;
        pairTorque += (msgs::Convert(contact.position(j)) - xWJ.Pos())
                          .Cross(weightedNormal);
        ++activePoints;
      }
      if (activePoints == 0)
        continue;

      // Distribute the macroscopic stiffness across active manifold points so
      // multi-point face contacts keep effective stiffness `contactStiffness`
      // while preserving center-of-pressure moments and alignment torques.
      const double kPerPoint =
          this->contactStiffness / static_cast<double>(activePoints);
      fExtWorld += kPerPoint * pairForce;
      tauExtWorld += kPerPoint * pairTorque;
    }
  }

  if (fExtWorld == math::Vector3d::Zero &&
      tauExtWorld == math::Vector3d::Zero)
  {
    return;
  }

  auto *jointWrench =
      _ecm.Component<components::JointTransmittedWrench>(_subtree.joint);
  if (jointWrench == nullptr)
    return;

  // JointTransmittedWrench is the parent-on-child wrench at the joint origin
  // in joint frame J. At quasi-static equilibrium: W_{parent->child} = -W_ext.
  const math::Quaterniond rJW = xWJ.Rot().Inverse();
  msgs::Wrench &wrenchMsg = jointWrench->Data();
  msgs::Set(wrenchMsg.mutable_force(),
            msgs::Convert(wrenchMsg.force()) - (rJW * fExtWorld));
  msgs::Set(wrenchMsg.mutable_torque(),
            msgs::Convert(wrenchMsg.torque()) - (rJW * tauExtWorld));
  _ecm.SetChanged(_subtree.joint,
                  components::JointTransmittedWrench::typeId,
                  ComponentState::PeriodicChange);
}

//////////////////////////////////////////////////
void KinematicForceTorque::RefreshTopology(EntityComponentManager &_ecm)
{
  const bool dirty =
      !this->topologyInitialized ||
      _ecm.EntityCount() != this->lastEntityCount ||
      ((_ecm.HasNewEntities() || _ecm.HasEntitiesMarkedForRemoval()) &&
       (HasNewOrRemoved<components::ForceTorque>(_ecm) ||
        HasNewOrRemoved<components::Joint>(_ecm) ||
        HasNewOrRemoved<components::Collision>(_ecm) ||
        HasNewOrRemoved<components::DetachableJoint>(_ecm)));
  if (!dirty)
    return;

  this->lastEntityCount = _ecm.EntityCount();
  this->topologyInitialized = true;
  this->sensorSubtrees.clear();

  // Discover unique parent joints of all ForceTorque sensors.
  std::unordered_set<Entity> sensorJoints;
  _ecm.Each<components::ForceTorque, components::ParentEntity>(
      [&](const Entity &, const components::ForceTorque *,
          const components::ParentEntity *_parent) -> bool
      {
        const Entity joint = _parent->Data();
        if (_ecm.EntityHasComponentType(joint, components::Joint::typeId))
        {
          sensorJoints.insert(joint);
        }
        return true;
      });
  if (sensorJoints.empty())
    return;

  const auto linkChildren = CollectDownstreamLinkChildren(_ecm);

  for (const Entity joint : sensorJoints)
  {
    const auto *childName = _ecm.Component<components::ChildLinkName>(joint);
    if (childName == nullptr)
      continue;

    const Entity jointModel = _ecm.ParentEntity(joint);
    const Entity childLink =
        ResolveJointLinkEntity(childName->Data(), jointModel, _ecm);
    if (childLink == kNullEntity)
      continue;

    SensorJointSubtree subtree;
    subtree.joint = joint;
    subtree.childLink = childLink;

    std::unordered_set<Entity> visitedLinks{childLink};
    std::vector<Entity> stack{childLink};
    while (!stack.empty())
    {
      const Entity current = stack.back();
      stack.pop_back();
      for (const Entity col : Link(current).Collisions(_ecm))
      {
        subtree.collisions.push_back(col);
        enableComponent<components::ContactSensorData>(_ecm, col);
      }

      auto it = linkChildren.find(current);
      if (it == linkChildren.end())
        continue;

      for (const Entity next : it->second)
      {
        if (visitedLinks.insert(next).second)
          stack.push_back(next);
      }
    }

    enableComponent<components::JointTransmittedWrench>(_ecm, joint);
    this->sensorSubtrees.push_back(std::move(subtree));
  }
}

GZ_ADD_PLUGIN(KinematicForceTorque,
              System,
              KinematicForceTorque::ISystemConfigure,
              KinematicForceTorque::ISystemConfigurePriority,
              KinematicForceTorque::ISystemUpdate)

GZ_ADD_PLUGIN_ALIAS(KinematicForceTorque,
                    "gz::sim::systems::KinematicForceTorque")
