/*
 * Copyright (C) 2020 Open Source Robotics Foundation
 * Copyright (C) 2023 Benjamin Perseghetti, Rudis Laboratories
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
#ifndef GZ_SIM_SYSTEMS_JOINTPOSITIONCONTROLLER_HH_
#define GZ_SIM_SYSTEMS_JOINTPOSITIONCONTROLLER_HH_

#include <memory>
#include <string>

#include <gz/sim/System.hh>

namespace gz
{
namespace sim
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE {
namespace systems
{
  // Forward declaration
  class JointPositionControllerPrivate;

  /// \brief Joint position controller which can be attached to a model with a
  /// reference to a single joint.
  ///
  /// A new Gazebo Transport topic is created to send target joint positions.
  /// The default topic name is
  /// `/model/<model_name>/joint/<joint_name>/<joint_index>/cmd_pos` without
  /// a namespace, or `<namespace>/cmd_pos` with a namespace.
  ///
  /// This topic accepts gz::msgs::Double values representing the target
  /// position. If you wish to change the topic on which this plugin listens
  /// you may use the `<topic>` parameter to specify which topic the plugin
  /// should listen on.
  ///
  /// ## System Parameters
  ///
  /// - `<joint_name>` The name of the joint to control. Required parameter.
  /// Can also include multiple `<joint_name>` for identical joints.
  /// The first joint provides the position and velocity feedback.
  ///
  /// - `<joint_index>` Axis of the joint to control. Optional parameter.
  /// The default value is 0.
  ///
  /// - `<use_actuator_msg>` True to enable the use of actuator message
  /// for position command. Relies on `<actuator_number>` for the
  /// index of the position actuator. When neither `<topic>` nor `<sub_topic>`
  /// is specified, the default topic is `/actuators` without a namespace, or
  /// `<namespace>/actuators` with a namespace.
  ///
  /// - `<actuator_number>` used with `<use_actuator_msg>` to set
  /// the index of the position actuator.
  ///
  /// - `<p_gain>` The proportional gain of the PID. Optional parameter.
  /// The default value is 1.
  ///
  /// - `<i_gain>` The integral gain of the PID. Optional parameter.
  /// The default value is 0.1.
  ///
  /// - `<d_gain>` The derivative gain of the PID. Optional parameter.
  /// By default, this acts on the rate of change of position error, including
  /// changes to the target position. The default value is 0.01.
  ///
  /// - `<derivative_on_measurement>` Use measured joint velocity for the PID
  /// derivative term, avoiding derivative kicks when the target changes.
  /// Optional parameter. The default value is false. When true, the derivative
  /// contribution is `-d_gain * joint_velocity`. The total PID command remains
  /// limited by `<cmd_min>` and `<cmd_max>`. The derivative term is applied as
  /// an explicit force; this option does not enable implicit joint damping.
  /// Ignored when `<use_velocity_commands>` is true.
  ///
  /// - `<i_max>` The integral upper limit of the PID. Optional parameter.
  /// The default value is 1.
  ///
  /// - `<i_min>` The integral lower limit of the PID. Optional parameter.
  /// The default value is -1.
  ///
  /// - `<cmd_max>` Output max value of the PID. Optional parameter.
  /// The default value is 1000.
  ///
  /// - `<cmd_min>` Output min value of the PID. Optional parameter.
  /// The default value is -1000.
  ///
  /// - `<cmd_offset>` Command offset (feed-forward) of the PID. Optional
  /// parameter. The default value is 0.
  ///
  /// - `<use_velocity_commands>` Bypasses the PID and creates a perfect
  /// position. The maximum speed on the joint can be set using the `<cmd_max>`
  /// tag.
  ///
  /// - `<topic>` Topic to receive commands in. Defaults to
  /// `/model/<model_name>/joint/<joint_name>/<joint_index>/cmd_pos` without
  /// a namespace, or `<namespace>/cmd_pos` with a namespace.
  /// Relative topic names are prefixed with the model namespace, while
  /// absolute topic names remain unchanged.
  ///
  /// - `<sub_topic>` Deprecated. Use `<topic>` instead.
  /// When specified, the topic is resolved as
  /// `/model/<model_name>/<sub_topic>` without a namespace, or
  /// `<namespace>/<sub_topic>` with a namespace.
  ///
  /// - `<initial_position>` Initial position of a joint. Optional parameter.
  /// The default value is 0.
  class JointPositionController
      : public System,
        public ISystemConfigure,
        public ISystemConfigureParameters,
        public ISystemPreUpdate
  {
    /// \brief Resolved topic names
    public: struct TopicNames
    {
      /// \brief Command topic name
      public: std::string cmdTopic;
    };

    /// \brief Constructor
    public: JointPositionController();

    /// \brief Destructor
    public: ~JointPositionController() override;

    // Documentation inherited
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited
    public: void ConfigureParameters(
                gz::transport::parameters::ParametersRegistry &_registry,
                gz::sim::EntityComponentManager &_ecm) override;

    // Documentation inherited
    public: void PreUpdate(
                const gz::sim::UpdateInfo &_info,
                gz::sim::EntityComponentManager &_ecm) override;

    /// \brief Get the resolved topic names
    public: TopicNames ResolvedTopicNames() const;

    /// \brief Private data pointer
    private: std::unique_ptr<JointPositionControllerPrivate> dataPtr;
  };
  }
}
}
}

#endif
