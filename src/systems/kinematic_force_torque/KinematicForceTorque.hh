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
#ifndef GZ_SIM_SYSTEMS_KINEMATIC_FORCE_TORQUE_HH_
#define GZ_SIM_SYSTEMS_KINEMATIC_FORCE_TORQUE_HH_

#include <cstddef>
#include <memory>
#include <vector>

#include <sdf/Element.hh>

#include <gz/sim/config.hh>
#include <gz/sim/Entity.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Types.hh>

namespace gz
{
namespace sim
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{
  /// \class KinematicForceTorque KinematicForceTorque.hh
  ///   gz/sim/systems/KinematicForceTorque.hh
  /// \brief World-level system that synthesizes Hookean contact wrenches on
  /// joints hosting force-torque sensors when links run in kinematic mode.
  ///
  /// When links are simulated kinematically (e.g. via the Physics system's
  /// `<kinematic>` mode), the physics engine does not generate contact
  /// constraint reaction forces. This system inspects geometric contact data
  /// (`components::ContactSensorData`, populated when downstream collisions
  /// have `<collide_without_contact>true</collide_without_contact>`) on
  /// kinematic links downstream of each force-torque sensor joint (across both
  /// structural SDF joints and runtime `components::DetachableJoint`s),
  /// synthesizes normal Hookean contact forces and moments about the sensor
  /// joint, and adds the resulting parent-on-child reaction wrench onto
  /// `components::JointTransmittedWrench` (preserving any baseline
  /// gravitational or inertial joint feedback written by the Physics system).
  /// Dynamic downstream links (`components::Kinematic` false or absent) are
  /// skipped so their physics-resolved contact forces are not double-counted.
  ///
  /// By default this system executes at priority
  /// `(kPhysicsPriority + kPostPhysicsSensorPriority) / 2` (-48), strictly
  /// after `Physics` (-64) and before `ForceTorque` (-32), so the standard
  /// `ForceTorque` system transforms and publishes the updated wrench in the
  /// same simulation step.
  ///
  /// ## Limitations (`bullet-featherstone`)
  ///
  /// With `bullet-featherstone`, when a kinematic link below a sensor collides
  /// with an external dynamic body, Bullet still solves a contact constraint
  /// between them. If the kinematic link belongs to a chain with a world-fixed
  /// (static) base or a dynamic ancestor, that solved contact force is already
  /// included in `JointTransmittedWrench`, so synthesizing a Hookean wrench for
  /// the same contact will double-count it. On a floating all-kinematic chain,
  /// Bullet discards constraint forces on the kinematic link in ABA, so
  /// external dynamic contacts are approximated by the penetration-based
  /// Hookean model rather than the solved contact impulse. Other physics
  /// engines implementing kinematic links may not exhibit this behavior.
  ///
  /// ## System Parameters
  ///
  /// - `<contact_stiffness>`: Optional positive Hookean contact stiffness in
  ///   N/m distributed across active contact points of each colliding pair.
  ///   Defaults to 60000.0 N/m.
  ///
  /// ## Example Usage
  ///
  /** \verbatim
    <world name="kinematic_world">
      <plugin
        filename="gz-sim-physics-system"
        name="gz::sim::systems::Physics">
        <kinematic>
          <enabled>true</enabled>
          <contacts><enabled>false</enabled></contacts>
        </kinematic>
      </plugin>
      <plugin
        filename="gz-sim-kinematic-force-torque-system"
        name="gz::sim::systems::KinematicForceTorque">
        <contact_stiffness>60000.0</contact_stiffness>
      </plugin>
      <plugin
        filename="gz-sim-forcetorque-system"
        name="gz::sim::systems::ForceTorque"/>
    </world>
  \endverbatim */
  class KinematicForceTorque
      : public System,
        public ISystemConfigure,
        public ISystemConfigurePriority,
        public ISystemUpdate
  {
    /// \brief Constructor.
    public: KinematicForceTorque() = default;

    /// \brief Destructor.
    public: ~KinematicForceTorque() override = default;

    // Documentation inherited.
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited.
    public: System::PriorityType ConfigurePriority() override;

    // Documentation inherited.
    public: void Update(const UpdateInfo &_info,
                        EntityComponentManager &_ecm) override;

    /// \brief Cached downstream collisions for one force-torque sensor joint.
    private: struct SensorJointSubtree
    {
      Entity joint{kNullEntity};
      Entity childLink{kNullEntity};
      std::vector<Entity> collisions;
    };

    /// \brief Synthesize and add the parent-on-child contact wrench in joint
    /// frame J onto `JointTransmittedWrench` for all external contacts on
    /// `_subtree`.
    private: void ApplySubtreeContactWrench(
        const SensorJointSubtree &_subtree,
        EntityComponentManager &_ecm) const;

    /// \brief Rebuild downstream subtrees and enable ContactSensorData
    /// components when relevant entities change.
    private: void RefreshTopology(EntityComponentManager &_ecm);

    private: std::vector<SensorJointSubtree> sensorSubtrees;
    private: std::size_t lastEntityCount{0};
    private: bool topologyInitialized{false};
    private: double contactStiffness{60000.0};
  };
}
}
}
}

#endif  // GZ_SIM_SYSTEMS_KINEMATIC_FORCE_TORQUE_HH_
