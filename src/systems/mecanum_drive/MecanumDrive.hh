/*
 * Copyright (C) 2021 Open Source Robotics Foundation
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
#ifndef GZ_SIM_SYSTEMS_MECANUMDRIVE_HH_
#define GZ_SIM_SYSTEMS_MECANUMDRIVE_HH_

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
  class MecanumDrivePrivate;

  /// \brief Mecanum drive controller which can be attached to a model
  /// with any number of front/back left/right wheels.
  ///
  /// ## System Parameters
  ///
  /// - `<front_left_joint>`: Name of a joint that controls a front left wheel.
  /// This element can appear multiple times, and must appear at least once.
  ///
  /// - `<front_right_joint>`: Name of a joint that controls a front right
  /// wheel. This element can appear multiple times, and must appear at least
  /// once.
  ///
  /// - `<back_left_joint>`: Name of a joint that controls a back left wheel.
  /// This element can appear multiple times, and must appear at least once.
  ///
  /// - `<back_right_joint>`: Name of a joint that controls a back right wheel.
  /// This element can appear multiple times, and must appear at least once.
  ///
  /// - `<wheelbase>`: Longitudinal distance between front and back wheels,
  /// in meters. This element is optional, although it is recommended to be
  /// included with an appropriate value. The default value is 1.0m.
  ///
  /// - `<wheel_separation>`: Lateral distance between left and right wheels,
  /// in meters. This element is optional, although it is recommended to be
  /// included with an appropriate value. The default value is 1.0m.
  ///
  /// - `<wheel_radius>`: Wheel radius in meters. This element is optional,
  /// although it is recommended to be included with an appropriate value. The
  /// default value is 0.2m.
  ///
  /// - `<odom_publish_frequency>`: Odometry publication frequency. This
  /// element is optional, and the default value is 50Hz.
  ///
  /// - `<max_command_age>`: Maximum age, in seconds of simulation time, of a
  /// velocity command. Once the latest command is older than this, the target
  /// velocity becomes zero. The speed, acceleration and jerk limits still
  /// apply, so the vehicle decelerates smoothly. This element is optional.
  /// A value less than or equal to zero, or omitting the element, disables the
  /// timeout. The default is disabled.
  ///
  /// - `<topic>`: Custom topic that this system will subscribe to in order to
  /// receive command velocity messages. This element is optional, and the
  /// default value is `/model/{name_of_model}/cmd_vel`. If the model has a
  /// namespace, the default topic becomes `{namespace}/cmd_vel`. The custom
  /// topic is then prefixed with the namespace if it does not start with `/`,
  /// or remains unchanged if it starts with `/`.
  ///
  /// - `<odom_topic>`: Custom topic on which this system will publish odometry
  /// messages. This element is optional, and the default value is
  /// `/model/{name_of_model}/odometry`. If the model has a namespace,
  /// the default topic becomes `{namespace}/odometry`. The custom topic is
  /// then prefixed with the namespace if it does not start with `/`, or
  /// remains unchanged if it starts with `/`.
  ///
  /// - `<tf_topic>`: Custom topic on which this system will publish the
  /// transform from `frame_id` to `child_frame_id`. This element is optional,
  ///  and the default value is `/model/{name_of_model}/tf`. If the model has
  /// a namespace, the default topic becomes `{namespace}/tf`. The custom topic
  /// is then prefixed with the namespace if it does not start with `/`, or
  /// remains unchanged if it starts with `/`.
  ///
  /// - `<frame_id>`: Custom `frame_id` field that this system will use as the
  /// origin of the odometry transform in both the `<tf_topic>`
  /// `gz.msgs.Pose_V` message and the `<odom_topic>`
  /// `gz.msgs.Odometry` message. This element if optional, and the
  /// default value is `{name_of_model}/odom`.
  ///
  /// - `<child_frame_id>`: Custom `child_frame_id` that this system will use as
  /// the target of the odometry transform in both the `<tf_topic>`
  /// `gz.msgs.Pose_V` message and the `<odom_topic>`
  /// `gz.msgs.Odometry` message. This element if optional,
  /// and the default value is `{name_of_model}/{name_of_link}`.
  ///
  /// - `<min_velocity>`: Sets both the minimum linear and minimum angular
  ///  velocity.
  ///
  /// - `<max_velocity>`: Sets both the maximum linear and maximum angular
  /// velocity.
  ///
  /// - `<min_acceleration>`: Sets both the minimum linear and minimum angular
  /// acceleration.
  ///
  /// - `<max_acceleration>`: Sets both the maximum linear and maximum angular
  /// acceleration.
  ///
  /// - `<min_jerk>`: Sets both the minimum linear and minimum angular jerk.
  ///
  /// - `<max_jerk>`: Sets both the maximum linear and maximum angular jerk.
  ///
  /// - `<min_linear_velocity>`: Sets the minimum linear velocity. Overrides
  /// `<min_velocity>` if set.
  ///
  /// - `<max_linear_velocity>`: Sets the maximum linear velocity. Overrides
  /// `<max_velocity>` if set.
  ///
  /// - `<min_angular_velocity>`: Sets the minimum angular velocity. Overrides
  /// `<min_velocity>` if set.
  ///
  /// - `<max_angular_velocity>`: Sets the maximum angular velocity. Overrides
  /// `<max_velocity>` if set.
  ///
  /// - `<min_linear_acceleration>`: Sets the minimum linear acceleration.
  /// Overrides `<min_acceleration>` if set.
  ///
  /// - `<max_linear_acceleration>`: Sets the maximum linear acceleration.
  /// Overrides `<max_acceleration>` if set.
  ///
  /// - `<min_angular_acceleration>`: Sets the minimum angular acceleration.
  /// Overrides `<min_acceleration>` if set.
  ///
  /// - `<max_angular_acceleration>`: Sets the maximum angular acceleration.
  /// Overrides `<max_acceleration>` if set.
  ///
  /// - `<min_linear_jerk>`: Sets the minimum linear jerk. Overrides
  /// `<min_jerk>` if set.
  ///
  /// - `<max_linear_jerk>`: Sets the maximum linear jerk. Overrides
  /// `<max_jerk>` if set.
  ///
  /// - `<min_angular_jerk>`: Sets the minimum angular jerk. Overrides
  /// `<min_jerk>` if set.
  ///
  /// - `<max_angular_jerk>`: Sets the maximum angular jerk. Overrides
  /// `<max_jerk>` if set.
  class MecanumDrive
      : public System,
        public ISystemConfigure,
        public ISystemPreUpdate,
        public ISystemPostUpdate
  {
    /// \brief Resolved topic names
    public: struct TopicNames
    {
      /// \brief Command velocity topic name
      public: std::string cmdVelTopic;

      /// \brief Odometry topic name
      public: std::string odomTopic;

      /// \brief TF topic name
      public: std::string tfTopic;
    };

    /// \brief Constructor
    public: MecanumDrive();

    /// \brief Destructor
    public: ~MecanumDrive();

    // Documentation inherited
    public: void Configure(const Entity &_entity,
                           const std::shared_ptr<const sdf::Element> &_sdf,
                           EntityComponentManager &_ecm,
                           EventManager &_eventMgr) override;

    // Documentation inherited
    public: void PreUpdate(
                const gz::sim::UpdateInfo &_info,
                gz::sim::EntityComponentManager &_ecm) override;

    // Documentation inherited
    public: void PostUpdate(
                const UpdateInfo &_info,
                const EntityComponentManager &_ecm) override;

    /// Get the resolved topic names
    public: TopicNames ResolvedTopicNames() const;

    /// \brief Private data pointer
    private: std::unique_ptr<MecanumDrivePrivate> dataPtr;
  };
  }
}
}
}

#endif
