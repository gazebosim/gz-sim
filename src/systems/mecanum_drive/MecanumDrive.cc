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

#include "MecanumDrive.hh"

#include <gz/msgs/odometry.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/twist.pb.h>

#include <chrono>
#include <limits>
#include <mutex>
#include <set>
#include <string>
#include <vector>

#include <gz/common/Profiler.hh>
#include <gz/math/MecanumDriveOdometry.hh>
#include <gz/math/Quaternion.hh>
#include <gz/math/SpeedLimiter.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/components/CanonicalLink.hh"
#include "gz/sim/components/JointPosition.hh"
#include "gz/sim/components/JointVelocityCmd.hh"
#include "gz/sim/Link.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/Util.hh"

using namespace gz;
using namespace sim;
using namespace systems;

/// \brief Velocity command.
struct Commands
{
  /// \brief Linear velocity.
  double lin;

  /// \brief Lateral velocity.
  double lat;

  /// \brief Angular velocity.
  double ang;

  Commands() : lin(0.0), lat(0.0), ang(0.0) {}
};

class gz::sim::systems::MecanumDrivePrivate
{
  /// \brief Callback for velocity subscription
  /// \param[in] _msg Velocity message
  public: void OnCmdVel(const gz::msgs::Twist &_msg);

  /// \brief Update odometry and publish an odometry message.
  /// \param[in] _info System update information.
  /// \param[in] _ecm The EntityComponentManager of the given simulation
  /// instance.
  public: void UpdateOdometry(const UpdateInfo &_info,
    const EntityComponentManager &_ecm);

  /// \brief Update the linear and angular velocities.
  /// \param[in] _info System update information.
  /// \param[in] _ecm The EntityComponentManager of the given simulation
  /// instance.
  public: void UpdateVelocity(const UpdateInfo &_info,
    const EntityComponentManager &_ecm);

  /// \brief Gazebo communication node.
  public: transport::Node node;

  /// \brief Entity of the front left joint
  public: std::vector<Entity> frontLeftJoints;

  /// \brief Entity of the front right joint
  public: std::vector<Entity> frontRightJoints;

  /// \brief Entity of the back left joint
  public: std::vector<Entity> backLeftJoints;

  /// \brief Entity of the back right joint
  public: std::vector<Entity> backRightJoints;

  /// \brief Name of front left joint
  public: std::vector<std::string> frontLeftJointNames;

  /// \brief Name of front right joint
  public: std::vector<std::string> frontRightJointNames;

  /// \brief Name of back left joint
  public: std::vector<std::string> backLeftJointNames;

  /// \brief Name of back right joint
  public: std::vector<std::string> backRightJointNames;

  /// \brief Calculated speed of front left joint
  public: double frontLeftJointSpeed{0};

  /// \brief Calculated speed of front right joint
  public: double frontRightJointSpeed{0};

  /// \brief Calculated speed of back left joint
  public: double backLeftJointSpeed{0};

  /// \brief Calculated speed of back right joint
  public: double backRightJointSpeed{0};

  /// \brief Lateral distance between left and right wheels
  public: double wheelSeparation{1.0};

  /// \brief Longitudinal distance between front and back wheels
  public: double wheelbase{1.0};

  /// \brief Wheel radius
  public: double wheelRadius{0.2};

  /// \brief Model interface
  public: Model model{kNullEntity};

  /// \brief The model's canonical link.
  public: Link canonicalLink{kNullEntity};

  /// \brief Resolved topic names
  public: MecanumDrive::TopicNames resolvedTopicNames;

  /// \brief Update period calculated from <odom__publish_frequency>.
  public: std::chrono::steady_clock::duration odomPubPeriod{0};

  /// \brief Last sim time odom was published.
  public: std::chrono::steady_clock::duration lastOdomPubTime{0};

  /// \brief Mecanum drive odometry.
  public: math::MecanumDriveOdometry odom;

  /// \brief Mecanum drive odometry message publisher.
  public: transport::Node::Publisher odomPub;

  /// \brief Mecanum drive tf message publisher.
  public: transport::Node::Publisher tfPub;

  /// \brief Linear velocity limiter.
  public: std::unique_ptr<gz::math::SpeedLimiter> limiterLin;

  /// \brief Angular velocity limiter.
  public: std::unique_ptr<gz::math::SpeedLimiter> limiterAng;

  /// \brief Previous control command.
  public: Commands last0Cmd;

  /// \brief Previous control command to last0Cmd.
  public: Commands last1Cmd;

  /// \brief Last target velocity requested.
  public: msgs::Twist targetVel;

  /// \brief A mutex to protect the target velocity command.
  public: std::mutex mutex;

  /// \brief Maximum age of a command. duration::max() means disabled.
  public: std::chrono::steady_clock::duration maxCommandAge
    {std::chrono::steady_clock::duration::max()};

  /// \brief Sim time at which the last command was stamped.
  public: std::chrono::steady_clock::duration lastCommandTime{0};

  /// \brief True if a command arrived and has not been stamped yet.
  public: bool hasNewCommand{false};

  /// \brief frame_id from sdf.
  public: std::string sdfFrameId;

  /// \brief child_frame_id from sdf.
  public: std::string sdfChildFrameId;
};

//////////////////////////////////////////////////
MecanumDrive::MecanumDrive() : dataPtr(std::make_unique<MecanumDrivePrivate>())
{
}

//////////////////////////////////////////////////
MecanumDrive::~MecanumDrive() = default;

//////////////////////////////////////////////////
void MecanumDrive::Configure(const Entity &_entity,
    const std::shared_ptr<const sdf::Element> &_sdf,
    EntityComponentManager &_ecm,
    EventManager &/*_eventMgr*/)
{
  this->dataPtr->model = Model(_entity);

  // Get the canonical link
  std::vector<Entity> links = _ecm.ChildrenByComponents(
      this->dataPtr->model.Entity(), components::CanonicalLink());
  if (!links.empty())
    this->dataPtr->canonicalLink = Link(links[0]);

  if (!this->dataPtr->model.Valid(_ecm))
  {
    gzerr << "MecanumDrive plugin should be attached to a model entity. "
           << "Failed to initialize." << std::endl;
    return;
  }

  // Get params from SDF
  auto sdfElem = _sdf->FindElement("front_left_joint");
  while (sdfElem)
  {
    this->dataPtr->frontLeftJointNames.push_back(sdfElem->Get<std::string>());
    sdfElem = sdfElem->GetNextElement("front_left_joint");
  }
  sdfElem = _sdf->FindElement("front_right_joint");
  while (sdfElem)
  {
    this->dataPtr->frontRightJointNames.push_back(sdfElem->Get<std::string>());
    sdfElem = sdfElem->GetNextElement("front_right_joint");
  }

  sdfElem = _sdf->FindElement("back_left_joint");
  while (sdfElem)
  {
    this->dataPtr->backLeftJointNames.push_back(sdfElem->Get<std::string>());
    sdfElem = sdfElem->GetNextElement("back_left_joint");
  }
  sdfElem = _sdf->FindElement("back_right_joint");
  while (sdfElem)
  {
    this->dataPtr->backRightJointNames.push_back(sdfElem->Get<std::string>());
    sdfElem = sdfElem->GetNextElement("back_right_joint");
  }

  this->dataPtr->wheelSeparation = _sdf->Get<double>("wheel_separation",
      this->dataPtr->wheelSeparation).first;
  this->dataPtr->wheelbase = _sdf->Get<double>("wheelbase",
      this->dataPtr->wheelbase).first;
  this->dataPtr->wheelRadius = _sdf->Get<double>("wheel_radius",
      this->dataPtr->wheelRadius).first;

  if (_sdf->HasElement("max_command_age"))
  {
    const double seconds = _sdf->Get<double>("max_command_age");
    if (seconds > 0)
    {
      this->dataPtr->maxCommandAge =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
          std::chrono::duration<double>(seconds));
      gzdbg << "MecanumDrive commands will time out after " << seconds
            << " seconds" << std::endl;
    }
    else
    {
      gzwarn << "MecanumDrive <max_command_age> <= 0, command timeout "
             << "disabled." << std::endl;
    }
  }

  // Instantiate the speed limiters.
  this->dataPtr->limiterLin = std::make_unique<gz::math::SpeedLimiter>();
  this->dataPtr->limiterAng = std::make_unique<gz::math::SpeedLimiter>();

  // Parse speed limiter parameters.

  // Min Velocity
  if (_sdf->HasElement("min_velocity"))
  {
    const double minVel = _sdf->Get<double>("min_velocity");
    this->dataPtr->limiterLin->SetMinVelocity(minVel);
    this->dataPtr->limiterAng->SetMinVelocity(minVel);
  }
  if (_sdf->HasElement("min_linear_velocity"))
  {
    const double minLinVel = _sdf->Get<double>("min_linear_velocity");
    this->dataPtr->limiterLin->SetMinVelocity(minLinVel);
  }
  if (_sdf->HasElement("min_angular_velocity"))
  {
    const double minAngVel = _sdf->Get<double>("min_angular_velocity");
    this->dataPtr->limiterAng->SetMinVelocity(minAngVel);
  }

  // Max Velocity
  if (_sdf->HasElement("max_velocity"))
  {
    const double maxVel = _sdf->Get<double>("max_velocity");
    this->dataPtr->limiterLin->SetMaxVelocity(maxVel);
    this->dataPtr->limiterAng->SetMaxVelocity(maxVel);
  }
  if (_sdf->HasElement("max_linear_velocity"))
  {
    const double maxLinVel = _sdf->Get<double>("max_linear_velocity");
    this->dataPtr->limiterLin->SetMaxVelocity(maxLinVel);
  }
  if (_sdf->HasElement("max_angular_velocity"))
  {
    const double maxAngVel = _sdf->Get<double>("max_angular_velocity");
    this->dataPtr->limiterAng->SetMaxVelocity(maxAngVel);
  }

  // Min Acceleration
  if (_sdf->HasElement("min_acceleration"))
  {
    const double minAccel = _sdf->Get<double>("min_acceleration");
    this->dataPtr->limiterLin->SetMinAcceleration(minAccel);
    this->dataPtr->limiterAng->SetMinAcceleration(minAccel);
  }
  if (_sdf->HasElement("min_linear_acceleration"))
  {
    const double minLinAccel = _sdf->Get<double>("min_linear_acceleration");
    this->dataPtr->limiterLin->SetMinAcceleration(minLinAccel);
  }
  if (_sdf->HasElement("min_angular_acceleration"))
  {
    const double minAngAccel = _sdf->Get<double>("min_angular_acceleration");
    this->dataPtr->limiterAng->SetMinAcceleration(minAngAccel);
  }

  // Max Acceleration
  if (_sdf->HasElement("max_acceleration"))
  {
    const double maxAccel = _sdf->Get<double>("max_acceleration");
    this->dataPtr->limiterLin->SetMaxAcceleration(maxAccel);
    this->dataPtr->limiterAng->SetMaxAcceleration(maxAccel);
  }
  if (_sdf->HasElement("max_linear_acceleration"))
  {
    const double maxLinAccel = _sdf->Get<double>("max_linear_acceleration");
    this->dataPtr->limiterLin->SetMaxAcceleration(maxLinAccel);
  }
  if (_sdf->HasElement("max_angular_acceleration"))
  {
    const double maxAngAccel = _sdf->Get<double>("max_angular_acceleration");
    this->dataPtr->limiterAng->SetMaxAcceleration(maxAngAccel);
  }

  // Min Jerk
  if (_sdf->HasElement("min_jerk"))
  {
    const double minJerk = _sdf->Get<double>("min_jerk");
    this->dataPtr->limiterLin->SetMinJerk(minJerk);
    this->dataPtr->limiterAng->SetMinJerk(minJerk);
  }
  if (_sdf->HasElement("min_linear_jerk"))
  {
    const double minLinJerk = _sdf->Get<double>("min_linear_jerk");
    this->dataPtr->limiterLin->SetMinJerk(minLinJerk);
  }
  if (_sdf->HasElement("min_angular_jerk"))
  {
    const double minAngJerk = _sdf->Get<double>("min_angular_jerk");
    this->dataPtr->limiterAng->SetMinJerk(minAngJerk);
  }

  // Max Jerk
  if (_sdf->HasElement("max_jerk"))
  {
    const double maxJerk = _sdf->Get<double>("max_jerk");
    this->dataPtr->limiterLin->SetMaxJerk(maxJerk);
    this->dataPtr->limiterAng->SetMaxJerk(maxJerk);
  }
  if (_sdf->HasElement("max_linear_jerk"))
  {
    const double maxLinJerk = _sdf->Get<double>("max_linear_jerk");
    this->dataPtr->limiterLin->SetMaxJerk(maxLinJerk);
  }
  if (_sdf->HasElement("max_angular_jerk"))
  {
    const double maxAngJerk = _sdf->Get<double>("max_angular_jerk");
    this->dataPtr->limiterAng->SetMaxJerk(maxAngJerk);
  }

  double odomFreq = _sdf->Get<double>("odom_publish_frequency", 50).first;
  if (odomFreq > 0)
  {
    std::chrono::duration<double> odomPer{1 / odomFreq};
    this->dataPtr->odomPubPeriod =
      std::chrono::duration_cast<std::chrono::steady_clock::duration>(odomPer);
  }

  // Setup odometry.
  this->dataPtr->odom.SetWheelParams(this->dataPtr->wheelSeparation,
      this->dataPtr->wheelbase,
      this->dataPtr->wheelRadius,
      this->dataPtr->wheelRadius);

  // Generate namespace
  const std::string ns = scopedNamespace(_ecm, this->dataPtr->model.Entity());
  const std::string defaultPrefix = "/model/" + this->dataPtr->model.Name(_ecm);

  // Subscribe to commands
  auto &resolvedTopicNames = this->dataPtr->resolvedTopicNames;
  TopicNameOptions cmdVelTopicOptions;
  cmdVelTopicOptions.sdfElementName = "topic";
  cmdVelTopicOptions.topicNamespace = ns;
  cmdVelTopicOptions.defaultTopicPrefix = defaultPrefix;
  cmdVelTopicOptions.defaultTopicSuffix = "cmd_vel";
  resolvedTopicNames.cmdVelTopic = resolvedTopicName(_sdf, cmdVelTopicOptions);
  if (resolvedTopicNames.cmdVelTopic.empty())
  {
    gzerr << "MecanumDrive failed to find a valid topic name for "
          << "twist messages. Check the <topic> and the namespace attribute "
          << "in the SDF." << std::endl;
    return;
  }
  else
  {
    gzmsg << "MecanumDrive subscribing to twist messages on ["
          << resolvedTopicNames.cmdVelTopic << "]" << std::endl;
    this->dataPtr->node.Subscribe(resolvedTopicNames.cmdVelTopic,
      &MecanumDrivePrivate::OnCmdVel, this->dataPtr.get());
  }

  // Publish odometry
  TopicNameOptions odomTopicOptions;
  odomTopicOptions.sdfElementName = "odom_topic";
  odomTopicOptions.topicNamespace = ns;
  odomTopicOptions.defaultTopicPrefix = defaultPrefix;
  odomTopicOptions.defaultTopicSuffix = "odometry";
  resolvedTopicNames.odomTopic = resolvedTopicName(_sdf, odomTopicOptions);
  if (resolvedTopicNames.odomTopic.empty())
  {
    gzerr << "MecanumDrive failed to find a valid topic name for "
          << "odometry messages. Check the <odom_topic> and the namespace "
          << "attribute in the SDF." << std::endl;
    return;
  }
  else
  {
    gzmsg << "MecanumDrive publishing odometry messages on ["
          << resolvedTopicNames.odomTopic << "]" << std::endl;
    this->dataPtr->odomPub = this->dataPtr->node.Advertise<msgs::Odometry>(
      resolvedTopicNames.odomTopic);
  }

  // Publish tf
  TopicNameOptions tfTopicOptions;
  tfTopicOptions.sdfElementName = "tf_topic";
  tfTopicOptions.topicNamespace = ns;
  tfTopicOptions.defaultTopicPrefix = defaultPrefix;
  tfTopicOptions.defaultTopicSuffix = "tf";
  resolvedTopicNames.tfTopic = resolvedTopicName(_sdf, tfTopicOptions);
  if (resolvedTopicNames.tfTopic.empty())
  {
    gzerr << "MecanumDrive failed to find a valid topic name for "
          << "tf messages. Check the <tf_topic> and the namespace attribute"
          << "in the SDF." << std::endl;
    return;
  }
  else
  {
    gzmsg << "MecanumDrive publishing tf messages on ["
          << resolvedTopicNames.tfTopic << "]" << std::endl;
    this->dataPtr->tfPub = this->dataPtr->node.Advertise<msgs::Pose_V>(
      resolvedTopicNames.tfTopic);
  }

  if (_sdf->HasElement("frame_id"))
    this->dataPtr->sdfFrameId = _sdf->Get<std::string>("frame_id");

  if (_sdf->HasElement("child_frame_id"))
    this->dataPtr->sdfChildFrameId = _sdf->Get<std::string>("child_frame_id");
}

//////////////////////////////////////////////////
void MecanumDrive::PreUpdate(const UpdateInfo &_info,
    EntityComponentManager &_ecm)
{
  GZ_PROFILE("MecanumDrive::PreUpdate");

  // \TODO(anyone) Support rewind
  if (_info.dt < std::chrono::steady_clock::duration::zero())
  {
    gzwarn << "Detected jump back in time ["
           << std::chrono::duration<double>(_info.dt).count()
           << "s]. System may not work properly." << std::endl;
  }

  // If the joints haven't been identified yet, look for them
  static std::set<std::string> warnedModels;
  auto modelName = this->dataPtr->model.Name(_ecm);
  if (this->dataPtr->frontLeftJoints.empty() ||
      this->dataPtr->frontRightJoints.empty() ||
      this->dataPtr->backLeftJoints.empty() ||
      this->dataPtr->backRightJoints.empty())
  {
    bool warned{false};
    for (const std::string &name : this->dataPtr->frontLeftJointNames)
    {
      Entity joint = this->dataPtr->model.JointByName(_ecm, name);
      if (joint != kNullEntity)
        this->dataPtr->frontLeftJoints.push_back(joint);
      else if (warnedModels.find(modelName) == warnedModels.end())
      {
        gzwarn << "Failed to find left joint [" << name << "] for model ["
                << modelName << "]" << std::endl;
        warned = true;
      }
    }

    for (const std::string &name : this->dataPtr->frontRightJointNames)
    {
      Entity joint = this->dataPtr->model.JointByName(_ecm, name);
      if (joint != kNullEntity)
        this->dataPtr->frontRightJoints.push_back(joint);
      else if (warnedModels.find(modelName) == warnedModels.end())
      {
        gzwarn << "Failed to find right joint [" << name << "] for model ["
                << modelName << "]" << std::endl;
        warned = true;
      }
    }

    for (const std::string &name : this->dataPtr->backLeftJointNames)
    {
      Entity joint = this->dataPtr->model.JointByName(_ecm, name);
      if (joint != kNullEntity)
        this->dataPtr->backLeftJoints.push_back(joint);
      else if (warnedModels.find(modelName) == warnedModels.end())
      {
        gzwarn << "Failed to find left joint [" << name << "] for model ["
                << modelName << "]" << std::endl;
        warned = true;
      }
    }

    for (const std::string &name : this->dataPtr->backRightJointNames)
    {
      Entity joint = this->dataPtr->model.JointByName(_ecm, name);
      if (joint != kNullEntity)
        this->dataPtr->backRightJoints.push_back(joint);
      else if (warnedModels.find(modelName) == warnedModels.end())
      {
        gzwarn << "Failed to find right joint [" << name << "] for model ["
                << modelName << "]" << std::endl;
        warned = true;
      }
    }

    if (warned)
    {
      warnedModels.insert(modelName);
    }
  }

  if (this->dataPtr->frontLeftJoints.empty() ||
      this->dataPtr->frontRightJoints.empty() ||
      this->dataPtr->backLeftJoints.empty() ||
      this->dataPtr->backRightJoints.empty())
  {
    return;
  }

  if (warnedModels.find(modelName) != warnedModels.end())
  {
    gzmsg << "Found joints for model [" << modelName
           << "], plugin will start working." << std::endl;
    warnedModels.erase(modelName);
  }

  // Nothing left to do if paused.
  if (_info.paused)
    return;

  for (Entity joint : this->dataPtr->frontLeftJoints)
  {
    // Update wheel velocity
    _ecm.SetComponentData<components::JointVelocityCmd>(joint,
      {this->dataPtr->frontLeftJointSpeed});
  }

  for (Entity joint : this->dataPtr->frontRightJoints)
  {
    // Update wheel velocity
    _ecm.SetComponentData<components::JointVelocityCmd>(joint,
      {this->dataPtr->frontRightJointSpeed});
  }

  for (Entity joint : this->dataPtr->backLeftJoints)
  {
    // Update wheel velocity
    _ecm.SetComponentData<components::JointVelocityCmd>(joint,
      {this->dataPtr->backLeftJointSpeed});
  }

  for (Entity joint : this->dataPtr->backRightJoints)
  {
    // Update wheel velocity
    _ecm.SetComponentData<components::JointVelocityCmd>(joint,
      {this->dataPtr->backRightJointSpeed});
  }

  // Create the joint position components if they don't exist.
  auto frontLeftPos = _ecm.Component<components::JointPosition>(
      this->dataPtr->frontLeftJoints[0]);
  if (!frontLeftPos && _ecm.HasEntity(this->dataPtr->frontLeftJoints[0]))
  {
    _ecm.CreateComponent(this->dataPtr->frontLeftJoints[0],
        components::JointPosition());
  }

  auto frontRightPos = _ecm.Component<components::JointPosition>(
      this->dataPtr->frontRightJoints[0]);
  if (!frontRightPos && _ecm.HasEntity(this->dataPtr->frontRightJoints[0]))
  {
    _ecm.CreateComponent(this->dataPtr->frontRightJoints[0],
        components::JointPosition());
  }

  auto backLeftPos = _ecm.Component<components::JointPosition>(
      this->dataPtr->backLeftJoints[0]);
  if (!backLeftPos && _ecm.HasEntity(this->dataPtr->backLeftJoints[0]))
  {
    _ecm.CreateComponent(this->dataPtr->backLeftJoints[0],
        components::JointPosition());
  }

  auto backRightPos = _ecm.Component<components::JointPosition>(
      this->dataPtr->backRightJoints[0]);
  if (!backRightPos && _ecm.HasEntity(this->dataPtr->backRightJoints[0]))
  {
    _ecm.CreateComponent(this->dataPtr->backRightJoints[0],
        components::JointPosition());
  }

}

//////////////////////////////////////////////////
void MecanumDrive::PostUpdate(const UpdateInfo &_info,
    const EntityComponentManager &_ecm)
{
  GZ_PROFILE("MecanumDrive::PostUpdate");
  // Nothing left to do if paused.
  if (_info.paused)
    return;

  this->dataPtr->UpdateVelocity(_info, _ecm);
  this->dataPtr->UpdateOdometry(_info, _ecm);
}

//////////////////////////////////////////////////
MecanumDrive::TopicNames MecanumDrive::ResolvedTopicNames() const
{
  return this->dataPtr->resolvedTopicNames;
}

//////////////////////////////////////////////////
void MecanumDrivePrivate::UpdateOdometry(const UpdateInfo &_info,
    const EntityComponentManager &_ecm)
{
  GZ_PROFILE("MecanumDrive::UpdateOdometry");
  // Initialize, if not already initialized.
  if (!this->odom.Initialized())
  {
    this->odom.Init(std::chrono::steady_clock::time_point(_info.simTime));
    return;
  }

  if (this->frontLeftJoints.empty()  ||
      this->frontRightJoints.empty() ||
      this->backLeftJoints.empty()   ||
      this->backRightJoints.empty())
    return;

  // Get the first joint positions for each wheel joint.
  auto frontLeftPos = _ecm.Component<components::JointPosition>(
    this->frontLeftJoints[0]);
  auto frontRightPos = _ecm.Component<components::JointPosition>(
    this->frontRightJoints[0]);
  auto backLeftPos = _ecm.Component<components::JointPosition>(
    this->backLeftJoints[0]);
  auto backRightPos = _ecm.Component<components::JointPosition>(
    this->backRightJoints[0]);

  // Abort if the joints were not found or just created.
  if (!frontLeftPos || !frontRightPos || !backLeftPos || !backRightPos ||
   frontLeftPos->Data().empty() || frontRightPos->Data().empty() ||
   backLeftPos->Data().empty() || backRightPos->Data().empty())
  {
    return;
  }

  this->odom.Update(frontLeftPos->Data()[0],
                    frontRightPos->Data()[0],
                    backLeftPos->Data()[0],
                    backRightPos->Data()[0],
                    std::chrono::steady_clock::time_point(_info.simTime));

  // Throttle publishing
  auto diff = _info.simTime - this->lastOdomPubTime;
  if (diff > std::chrono::steady_clock::duration::zero() &&
      diff < this->odomPubPeriod)
  {
    return;
  }
  this->lastOdomPubTime = _info.simTime;

  // Construct the odometry message and publish it.
  msgs::Odometry msg;
  msg.mutable_pose()->mutable_position()->set_x(this->odom.X());
  msg.mutable_pose()->mutable_position()->set_y(this->odom.Y());

  math::Quaterniond orientation(0, 0, *this->odom.Heading());
  msgs::Set(msg.mutable_pose()->mutable_orientation(), orientation);

  msg.mutable_twist()->mutable_linear()->set_x(this->odom.LinearVelocity());
  msg.mutable_twist()->mutable_linear()->set_y(this->odom.LateralVelocity());
  msg.mutable_twist()->mutable_angular()->set_z(*this->odom.AngularVelocity());

  // Set the time stamp in the header
  msg.mutable_header()->mutable_stamp()->CopyFrom(
      convert<msgs::Time>(_info.simTime));

  // Set the frame id.
  auto frame = msg.mutable_header()->add_data();
  frame->set_key("frame_id");
  if (this->sdfFrameId.empty())
  {
    frame->add_value(this->model.Name(_ecm) + "/odom");
  }
  else
  {
    frame->add_value(this->sdfFrameId);
  }

  std::optional<std::string> linkName = this->canonicalLink.Name(_ecm);
  if (this->sdfChildFrameId.empty())
  {
    if (linkName)
    {
      auto childFrame = msg.mutable_header()->add_data();
      childFrame->set_key("child_frame_id");
      childFrame->add_value(this->model.Name(_ecm) + "/" + *linkName);
    }
  }
  else
  {
    auto childFrame = msg.mutable_header()->add_data();
    childFrame->set_key("child_frame_id");
    childFrame->add_value(this->sdfChildFrameId);
  }

  // Construct the Pose_V/tf message and publish it.
  msgs::Pose_V tfMsg;
  gz::msgs::Pose *tfMsgPose = tfMsg.add_pose();
  tfMsgPose->mutable_header()->CopyFrom(*msg.mutable_header());
  tfMsgPose->mutable_position()->CopyFrom(msg.mutable_pose()->position());
  tfMsgPose->mutable_orientation()->CopyFrom(msg.mutable_pose()->orientation());

  // Publish the messages
  this->odomPub.Publish(msg);
  this->tfPub.Publish(tfMsg);
}

//////////////////////////////////////////////////
void MecanumDrivePrivate::UpdateVelocity(
    const UpdateInfo &_info,
    const EntityComponentManager &/*_ecm*/)
{
  GZ_PROFILE("MecanumDrive::UpdateVelocity");

  double linVel;
  double latVel;
  double angVel;
  std::chrono::steady_clock::duration lastCmdTime;
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    if (this->hasNewCommand)
    {
      this->lastCommandTime = _info.simTime;
      this->hasNewCommand = false;
    }
    lastCmdTime = this->lastCommandTime;
    linVel = this->targetVel.linear().x();
    latVel = this->targetVel.linear().y();
    angVel = this->targetVel.angular().z();
  }

  // Zero the target if the command is too old. The limiters below still
  // apply, so deceleration stays smooth.
  if (this->maxCommandAge != std::chrono::steady_clock::duration::max() &&
      (_info.simTime - lastCmdTime) > this->maxCommandAge)
  {
    linVel = 0;
    latVel = 0;
    angVel = 0;
  }

  // Limit the target velocity if needed.
  this->limiterLin->Limit(
      linVel, this->last0Cmd.lin, this->last1Cmd.lin, _info.dt);
  this->limiterLin->Limit(
      latVel, this->last0Cmd.lat, this->last1Cmd.lat, _info.dt);
  this->limiterAng->Limit(
      angVel, this->last0Cmd.ang, this->last1Cmd.ang, _info.dt);

  // Update history of commands.
  this->last1Cmd = last0Cmd;
  this->last0Cmd.lin = linVel;
  this->last0Cmd.lat = latVel;
  this->last0Cmd.ang = angVel;

  // constant used in computing target velocities
  const double angularLength = 0.5 * (this->wheelSeparation + this->wheelbase);
  const double invWheelRadius = 1 / this->wheelRadius;

  // Convert the target velocities to joint velocities.
  // These calculations are based on the following references:
  // https://robohub.org/drive-kinematics-skid-steer-and-mecanum-ros-twist-included
  // https://research.ijcaonline.org/volume113/number3/pxc3901586.pdf
  this->frontLeftJointSpeed =
    (linVel - latVel - angVel * angularLength) * invWheelRadius;
  this->frontRightJointSpeed =
    (linVel + latVel + angVel * angularLength) * invWheelRadius;
  this->backLeftJointSpeed =
    (linVel + latVel - angVel * angularLength) * invWheelRadius;
  this->backRightJointSpeed =
    (linVel - latVel + angVel * angularLength) * invWheelRadius;
}

//////////////////////////////////////////////////
void MecanumDrivePrivate::OnCmdVel(const msgs::Twist &_msg)
{
  std::lock_guard<std::mutex> lock(this->mutex);
  this->targetVel = _msg;
  this->hasNewCommand = true;
}

GZ_ADD_PLUGIN(MecanumDrive,
                    gz::sim::System,
                    MecanumDrive::ISystemConfigure,
                    MecanumDrive::ISystemPreUpdate,
                    MecanumDrive::ISystemPostUpdate)

GZ_ADD_PLUGIN_ALIAS(MecanumDrive,
                          "gz::sim::systems::MecanumDrive")
