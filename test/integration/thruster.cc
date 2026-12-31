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

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/Utility.hh>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/math/Helpers.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/Publisher.hh>
#include <gz/transport/WaitHelpers.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/Link.hh"
#include "gz/sim/Model.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/SystemLoader.hh"
#include "gz/sim/TestFixture.hh"
#include "gz/sim/Util.hh"
#include "gz/sim/World.hh"

#include "gz/sim/components/ExternalWorldWrenchCmd.hh"
#include "gz/sim/components/JointAxis.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/ThrusterCmd.hh"

#include "test_config.hh"
#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;

class ThrusterTest : public InternalFixture<::testing::Test>
{
  /// \brief Test a world file
  /// \param[in] _world Path to world file
  /// \param[in] _namespace Namespace for topic
  /// \param[in] _topic Thrust topic
  /// \param[in] _thrustCoefficient Thrust coefficient
  /// \param[in] _density Fluid density
  /// \param[in] _diameter Propeller diameter
  /// \param[in] _baseTol Base tolerance for most quantities
  /// \param[in] _useAngVelCmd Send commands in angular velocity instead of
  /// force
  /// \param[in] _mass Mass of the body being propelled.
  /// \param[in] _deadband deadband value in newtons
  /// \param[in] _dp_topic deadband enable topic
  public: void TestWorld(const std::string &_world,
      const std::string &_namespace, const std::string &_topic,
      double _thrustCoefficient, double _density, double _diameter,
      double _baseTol, double _wakeFraction = 0.2, double _alpha_1 = 1,
      double _alpha_2 = 0, bool _calculateCoefficient = false,
      bool _useAngVelCmd = false, double _mass = 100.1,
      double _deadband = 0,
      const std::string &_db_topic = std::string());
};

//////////////////////////////////////////////////
void ThrusterTest::TestWorld(const std::string &_world,
    const std::string &_namespace, const std::string &_topic,
    double _thrustCoefficient, double _density, double _diameter,
    double _baseTol, double _wakeFraction, double _alpha1, double _alpha2,
    bool _calculateCoefficient, bool _useAngVelCmd, double _mass,
    double _deadband, const std::string &_db_topic)
{
  // Start server
  ServerConfig serverConfig;
  serverConfig.SetSdfFile(_world);

  TestFixture fixture(serverConfig);

  Model model;
  Link propeller;
  std::vector<math::Pose3d> modelPoses;
  std::vector<math::Vector3d> propellerAngVels;
  std::vector<math::Vector3d> propellerLinVels;
  math::Pose3d jointPose, linkWorldPose;
  math::Vector3d jointAxis;
  double dt{0.0};
  // Magnitude of the wrench the thruster applied in the current step.
  double appliedThrust{0.0};
  fixture.
  OnConfigure(
    [&](const gz::sim::Entity &_worldEntity,
      const std::shared_ptr<const sdf::Element> &/*_sdf*/,
      gz::sim::EntityComponentManager &_ecm,
      gz::sim::EventManager &/*_eventMgr*/)
    {
      World world(_worldEntity);

      auto modelEntity = world.ModelByName(_ecm, "sub");
      EXPECT_NE(modelEntity, kNullEntity);
      model = Model(modelEntity);

      auto jointEntity = model.JointByName(_ecm, "propeller_joint");
      jointAxis =
        _ecm.Component<components::JointAxis>(
        jointEntity)->Data().Xyz();
      jointPose = _ecm.Component<components::Pose>(
          jointEntity)->Data();

      auto propellerEntity = model.LinkByName(_ecm, "propeller");
      EXPECT_NE(propellerEntity, kNullEntity);

      propeller = Link(propellerEntity);
      propeller.EnableVelocityChecks(_ecm);
    }).
  OnPreUpdate([&](const sim::UpdateInfo &/*_info*/,
                  sim::EntityComponentManager &_ecm)
    {
      // The thruster system runs before this hook, so the wrench it added
      // to the propeller link for this step is still pending here. Physics
      // clears it afterwards.
      appliedThrust = 0.0;
      auto wrench = _ecm.Component<components::ExternalWorldWrenchCmd>(
          propeller.Entity());
      if (wrench)
        appliedThrust = msgs::Convert(wrench->Data().force()).Length();
    }).
  OnPostUpdate([&](const sim::UpdateInfo &_info,
                            const sim::EntityComponentManager &_ecm)
    {
      dt = std::chrono::duration<double>(_info.dt).count();

      auto modelPose = worldPose(model.Entity(), _ecm);
      modelPoses.push_back(modelPose);

      auto propellerAngVel = propeller.WorldAngularVelocity(_ecm);
      ASSERT_TRUE(propellerAngVel);
      propellerAngVels.push_back(propellerAngVel.value());

      auto proellerLinVel = propeller.WorldLinearVelocity(_ecm);
      ASSERT_TRUE(proellerLinVel);
      propellerLinVels.push_back(proellerLinVel.value());
    }).
  Finalize();

  // Commands are delivered asynchronously by the transport publish thread,
  // so stepping right after publishing may run several iterations before
  // the thruster receives the command. Step one iteration at a time until
  // the thruster applies the expected thrust, keeping only the last sample
  // recorded before that, so the checks that follow start from the state
  // right before the command took effect.
  auto waitForThrust = [&](double _thrust)
  {
    auto keepLast = [](auto &_samples)
    {
      if (_samples.size() > 1)
        _samples.erase(_samples.begin(), _samples.end() - 1);
    };

    const int maxSteps{5000};
    int steps{0};
    for (; !math::equal(appliedThrust, _thrust, 1e-6) && steps < maxSteps;
         ++steps)
    {
      keepLast(modelPoses);
      keepLast(propellerAngVels);
      keepLast(propellerLinVels);
      fixture.Server()->Run(true, 1, false);
    }
    EXPECT_LT(steps, maxSteps);
    EXPECT_NEAR(_thrust, appliedThrust, 1e-6);
  };

  // Check initial position
  fixture.Server()->Run(true, 100, false);
  EXPECT_EQ(100u, modelPoses.size());
  EXPECT_EQ(100u, propellerAngVels.size());
  EXPECT_EQ(100u, propellerLinVels.size());

  EXPECT_NE(model.Entity(), kNullEntity);
  EXPECT_NE(propeller.Entity(), kNullEntity);

  for (const auto &pose : modelPoses)
  {
    EXPECT_EQ(math::Pose3d(), pose);
  }
  modelPoses.clear();
  for (const auto &vel : propellerAngVels)
  {
    EXPECT_EQ(math::Vector3d::Zero, vel);
  }
  propellerAngVels.clear();
  propellerLinVels.clear();

  // Publish command and check that vehicle moved
  transport::Node node;
  auto pub = node.Advertise<msgs::Double>(_topic);
  transport::Node::Publisher db_pub;
  if (!_db_topic.empty()) {
    // create publisher only if topic is not empty, otherwise tests will get
    // get complains
    db_pub = node.Advertise<msgs::Boolean>(_db_topic);
  }

  EXPECT_TRUE(transport::waitUntil([&]
    {
      return pub.HasConnections() &&
          (_db_topic.empty() || db_pub.HasConnections());
    }, std::chrono::seconds(3), std::chrono::milliseconds(100)));

  // Test the cmd limits specified in the world file. These should be:
  //    if (use_angvel_cmd && thrust_coefficient < 0):
  //        min_thrust = -300
  //        max_thrust = 0
  //    else:
  //        min_thrust = 0
  //        max_thrust = 300
  double invalidCmd = (_useAngVelCmd && _thrustCoefficient < 0) ? 1000 : -1000;
  if (_namespace == "deadband")
  {
    // an invalid command in case the deadband is enabled is a command
    // below the deadband threshold
    invalidCmd = _deadband / 2.0;
    // note that in the deadband world, deadband is enabled by default,
    // because the deadband parameter is specified.
  }
  msgs::Double msg;
  msg.set_data(invalidCmd);
  pub.Publish(msg);

  // Check no movement because of invalid commands
  fixture.Server()->Run(true, 100, false);
  ASSERT_FALSE(modelPoses.empty());
  EXPECT_DOUBLE_EQ(0.0, modelPoses.back().Pos().X());
  EXPECT_EQ(100u, modelPoses.size());
  EXPECT_EQ(100u, propellerAngVels.size());
  EXPECT_EQ(100u, propellerLinVels.size());

  // max allowed force
  double force{300.0};

  // See Thor I Fossen's  "Guidance and Control of ocean vehicles" p. 246
  // omega = sqrt(thrust /
  //     (fluid_density * thrust_coefficient * propeller_diameter ^ 4))
  auto omega = sqrt(abs(force / (_density * _thrustCoefficient *
          pow(_diameter, 4))));
  // Account for negative thrust and/or negative thrust coefficient
  omega *= (force * _thrustCoefficient > 0 ? 1 : -1);

  msg.Clear();
  if(!_useAngVelCmd)
  {
    msg.set_data(force);
  }
  else
  {
    msg.set_data(omega);
  }
  pub.Publish(msg);
  waitForThrust(force);
  auto samplesBeforeRun = modelPoses.size();

  // Check movement
  if (_namespace != "lowbattery")
  {
    const int maxRuns{30};
    int runs{0};
    for (; modelPoses.back().Pos().X() < 5.0 && runs < maxRuns; ++runs)
    {
      fixture.Server()->Run(true, 100, false);
    }
    EXPECT_LT(runs, maxRuns);
    EXPECT_LT(5.0, modelPoses.back().Pos().X());

    EXPECT_EQ(100u * runs + samplesBeforeRun, modelPoses.size());
    EXPECT_EQ(100u * runs + samplesBeforeRun, propellerAngVels.size());
    EXPECT_EQ(100u * runs + samplesBeforeRun, propellerLinVels.size());
  }

  // F = m * a
  // s = a * t^2 / 2
  // F = m * 2 * s / t^2
  // s = F * t^2 / 2m
  double xTol{1e-2};
  for (unsigned int i = 0; i < modelPoses.size(); ++i)
  {
    if (_namespace == "lowbattery" && i > 545)
    {
      // Battery discharged should not accelerate
      EXPECT_NEAR(modelPoses[i-1].Pos().X() - modelPoses[i-2].Pos().X(),
        modelPoses[i].Pos().X() - modelPoses[i-1].Pos().X(), 1e-6);
      continue;
    }

    auto pose = modelPoses[i];
    auto time = dt * i;
    EXPECT_NEAR(force * time * time / (2 * _mass), pose.Pos().X(), xTol);
    EXPECT_NEAR(0.0, pose.Pos().Y(), _baseTol);
    EXPECT_NEAR(0.0, pose.Pos().Z(), _baseTol);
    EXPECT_NEAR(0.0, pose.Rot().Pitch(), _baseTol);
    EXPECT_NEAR(0.0, pose.Rot().Yaw(), _baseTol);

    // The joint velocity command adds some roll to the body which the PID
    // wrench doesn't
    if (_namespace == "custom" || _namespace == "lowbattery")
      EXPECT_NEAR(0.0, pose.Rot().Roll(), 0.1);
    else
      EXPECT_NEAR(0.0, pose.Rot().Roll(), _baseTol);
  }

  auto jointWorldPose = linkWorldPose * jointPose;
  auto unitVector = jointWorldPose.Rot().RotateVector(jointAxis).Normalize();

  double omegaTol{1e-1};
  for (unsigned int i = 0; i < propellerAngVels.size(); ++i)
  {
    auto angularVelocity = propellerAngVels[i].Dot(unitVector);
    // See Thor I Fossen's  "Guidance and Control of ocean vehicles" p. 246:
    // thrust_coefficient = alpha_1 + alpha_2 * (((1-wake_fraction) *
    //    linear_velocity) / (angular_velocity * propeller_diameter))
    // omega = sqrt(thrust /
    //     (fluid_density * thrust_coefficient * propeller_diameter ^ 4))
    if (_calculateCoefficient && !gz::math::equal(angularVelocity, 0.0))
    {
      _thrustCoefficient = _alpha1 + _alpha2 * (((1 - _wakeFraction) *
          propellerLinVels[i].Length()) / (angularVelocity * _diameter));
    }
    omega = sqrt(abs(force / (_density * _thrustCoefficient *
        pow(_diameter, 4))));
    // Account for negative thrust and/or negative thrust coefficient
    omega *= (force * _thrustCoefficient > 0 ? 1 : -1);

    auto angVel = propellerAngVels[i];
    // It takes a few iterations to reach the speed
    if (i > 25)
    {
      if (_namespace == "lowbattery" && i > 545)
      {
        EXPECT_NEAR(0.0, angVel.X(), _baseTol);
      }
      else if (_namespace == "deadband")
      {
        continue;
      }
      else
      {
        ASSERT_NEAR(omega, angVel.X(), omegaTol) << i;
      }
    }
    EXPECT_NEAR(0.0, angVel.Y(), _baseTol);
    EXPECT_NEAR(0.0, angVel.Z(), _baseTol);
  }
  modelPoses.clear();
  propellerAngVels.clear();
  propellerLinVels.clear();
  // Make sure that when the deadband is disabled
  // commands below the deadband should create a movement
  msgs::Boolean db_msg;
  if (_namespace == "deadband")
  {
    force = _deadband / 2.0;
    // disable the deadband
    db_msg.set_data(false);
    db_pub.Publish(db_msg);
    // And we send a command that is below the deadband threshold
    msg.set_data(force);
    pub.Publish(msg);
    waitForThrust(force);
    samplesBeforeRun = modelPoses.size();
    // When the deadband is disabled, any command value
    // (especially values below the deadband threshold) should move the model
    fixture.Server()->Run(true, 1000, false);

    // make sure we have run a 1000 times
    EXPECT_EQ(1000u + samplesBeforeRun, modelPoses.size());
    EXPECT_EQ(1000u + samplesBeforeRun, propellerAngVels.size());
    EXPECT_EQ(1000u + samplesBeforeRun, propellerLinVels.size());

    // the model should have moved. Note that the distance moved is small
    // This is because we are sending small forces (deadband/2)
    EXPECT_LT(0.1, modelPoses.back().Pos().X());

    // Check that the propeller are rotating
    omega = sqrt(abs(force / (_density * _thrustCoefficient *
        pow(_diameter, 4))));
    // Account for negative thrust and/or negative thrust coefficient
    omega *= (force * _thrustCoefficient > 0 ? 1 : -1);

    // it takes a few iteration to reach the speed
    for (unsigned int i = 25; i < propellerAngVels.size(); ++i)
    {
      EXPECT_NEAR(omega, propellerAngVels[i].X(), omegaTol) << i;
    }
    modelPoses.clear();
    propellerAngVels.clear();
    propellerLinVels.clear();
    // re-enable the deadband
    db_msg.set_data(true);
    db_pub.Publish(db_msg);
  }

}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(AngVelCmdControl))
{
  const std::string ns{"custom"};
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_vel";

  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "thruster_ang_vel_cmd.sdf");

  //  Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, 0.005, 950, 0.2, 1e-2, 0.2, 1, 0, false,
                  true, 100.01);
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(CcwForceCmdControl))
{
  const std::string ns{"custom"};
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_thrust";

  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
    "test", "worlds", "thruster_ccw_force_cmd.sdf");

  //  Viewed from stern to bow the propeller spins counter-clockwise
  //  Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, -0.005, 950, 0.2, 1e-2);
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(CcwAngVelCmdControl))
{
  const std::string ns{"custom"};
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_vel";

  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
    "test", "worlds", "thruster_ccw_ang_vel_cmd.sdf");

  //  Viewed from stern to bow the propeller spins counter-clockwise
  //  Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, -0.005, 950, 0.2, 1e-2, 0.2, 1, 0, false,
      true);
}

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(PIDControl))
{
  const std::string ns{"sub"};
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_thrust";
  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "thruster_pid.sdf");

  // Tolerance could be lower (1e-6) if the joint pose had a precise 180
  // rotation
  this->TestWorld(world, ns, topic, 0.004, 1000, 0.2, 1e-4);
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(PIDGains))
{
  const unsigned int sampleCount{501};
  auto recordTrace = [&](const std::string &_gains, std::vector<double> &_trace)
  {
    ServerConfig serverConfig;
    serverConfig.SetSdfString(R"(
<sdf version="1.9">
  <world name="thruster_pid_gains">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <gravity>0 0 0</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <model name="sub">
      <link name="body">
        <pose>0 0 0 0 1.57 0</pose>
        <inertial>
          <mass>100</mass>
          <inertia>
            <ixx>33.89</ixx>
            <iyy>33.89</iyy>
            <izz>1.125</izz>
          </inertia>
        </inertial>
      </link>
      <link name="propeller">
        <pose>-1.05 0 0 0 0 0</pose>
        <inertial>
          <mass>0.1</mass>
          <inertia>
            <ixx>0.000354167</ixx>
            <iyy>0.000021667</iyy>
            <izz>0.000334167</izz>
          </inertia>
        </inertial>
      </link>
      <joint name="propeller_joint" type="revolute">
        <pose>0 0 0 0 3.14159265 0</pose>
        <parent>body</parent>
        <child>propeller</child>
        <axis>
          <xyz>-1 0 0</xyz>
          <limit>
            <lower>-1e+12</lower>
            <upper>1e+12</upper>
            <effort>-1</effort>
            <velocity>-1</velocity>
          </limit>
        </axis>
      </joint>
      <plugin filename="gz-sim-thruster-system"
              name="gz::sim::systems::Thruster">
        <joint_name>propeller_joint</joint_name>
        <thrust_coefficient>0.004</thrust_coefficient>
        <fluid_density>1000</fluid_density>
        <propeller_diameter>0.2</propeller_diameter>
        <max_thrust_cmd>300</max_thrust_cmd>
        <min_thrust_cmd>0</min_thrust_cmd>
        )" + _gains + R"(
      </plugin>
    </model>
  </world>
</sdf>)");

    Link propeller;
    TestFixture fixture(serverConfig);
    fixture.OnConfigure([&](const Entity &_worldEntity,
        const std::shared_ptr<const sdf::Element> &,
        EntityComponentManager &_ecm, EventManager &)
    {
      const World world(_worldEntity);
      const auto modelEntity = world.ModelByName(_ecm, "sub");
      ASSERT_NE(modelEntity, kNullEntity);
      const Model model(modelEntity);
      const auto propellerEntity = model.LinkByName(_ecm, "propeller");
      ASSERT_NE(propellerEntity, kNullEntity);
      propeller = Link(propellerEntity);
      propeller.EnableVelocityChecks(_ecm);
    });
    fixture.OnPostUpdate([&](const UpdateInfo &,
        const EntityComponentManager &_ecm)
    {
      const auto angularVelocity = propeller.WorldAngularVelocity(_ecm);
      ASSERT_TRUE(angularVelocity);
      const double speed = angularVelocity.value().Length();
      // Begin each trace at the first response to the asynchronous command.
      if (!_trace.empty() || speed > 1e-3)
        _trace.push_back(speed);
    });
    fixture.Finalize();

    transport::Node node;
    auto pub = node.Advertise<msgs::Double>(
        "/model/sub/joint/propeller_joint/cmd_thrust");
    ASSERT_TRUE(transport::waitUntil([&]
    {
      return pub.HasConnections();
    }, std::chrono::seconds(3), std::chrono::milliseconds(100)));

    msgs::Double msg;
    msg.set_data(10.0);
    ASSERT_TRUE(pub.Publish(msg));
    ASSERT_TRUE(transport::waitUntil([&]
    {
      fixture.Server()->Run(true, 1, false);
      return !_trace.empty();
    }, std::chrono::seconds(3), std::chrono::milliseconds(100)))
        << "No propeller motion with " << _gains;
    fixture.Server()->Run(true, sampleCount - 1, false);
  };

  const std::string pGain{"<p_gain>0.002</p_gain>"};
  std::vector<double> pOnly, withIntegral, withDerivative, doubledP;
  recordTrace(pGain, pOnly);
  recordTrace(pGain + "<i_gain>0.05</i_gain>", withIntegral);
  recordTrace(pGain + "<d_gain>0.00005</d_gain>", withDerivative);
  recordTrace("<p_gain>0.004</p_gain>", doubledP);

  ASSERT_EQ(sampleCount, pOnly.size());
  ASSERT_EQ(sampleCount, withIntegral.size());
  ASSERT_EQ(sampleCount, withDerivative.size());
  ASSERT_EQ(sampleCount, doubledP.size());

  auto maxDifference = [&](const std::vector<double> &_trace)
  {
    double difference{0.0};
    for (unsigned int i = 0; i < sampleCount; ++i)
      difference = std::max(difference, std::abs(_trace[i] - pOnly[i]));
    return difference;
  };
  const double minDifference{0.1};  // rad/s
  EXPECT_GT(maxDifference(withIntegral), minDifference) << "i_gain";
  EXPECT_GT(maxDifference(withDerivative), minDifference) << "d_gain";
  EXPECT_GT(maxDifference(doubledP), minDifference) << "p_gain control";
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(VelocityControl))
{
  const std::string ns = "custom";
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_thrust";
  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "thruster_vel_cmd.sdf");

  // Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, 0.005, 950, 0.25, 1e-2);
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(BatteryIntegration))
{
  const std::string ns = "lowbattery";
  const std::string topic =  ns + "/thrust";
  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "thruster_battery.sdf");

  // Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, 0.005, 950, 0.25, 1e-2);
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(ThrustCoefficient))
{
  const std::string ns = "custom";
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_thrust";
  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "thrust_coefficient.sdf");

  // Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, 1, 950, 0.25, 1e-2, 0.2, 0.9, 0.01, true);
}

/////////////////////////////////////////////////
// The propeller should keep the commanded speed while the thrust coefficient
// changes.
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(AngVelCmdCoefficient))
{
  ServerConfig serverConfig;
  serverConfig.SetSdfString(R"(
<sdf version="1.9">
  <world name="thruster_ang_vel_cmd_coefficient">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>0</real_time_factor>
    </physics>
    <gravity>0 0 0</gravity>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <model name="sub">
      <link name="body">
        <inertial>
          <mass>100</mass>
          <inertia>
            <ixx>1.125</ixx>
            <iyy>33.89</iyy>
            <izz>33.89</izz>
          </inertia>
        </inertial>
      </link>
      <link name="propeller">
        <pose>-1.05 0 0 0 0 0</pose>
        <inertial>
          <mass>0.1</mass>
          <inertia>
            <ixx>0.000354167</ixx>
            <iyy>0.000021667</iyy>
            <izz>0.000334167</izz>
          </inertia>
        </inertial>
      </link>
      <joint name="propeller_joint" type="revolute">
        <parent>body</parent>
        <child>propeller</child>
        <axis>
          <xyz>1 0 0</xyz>
          <limit>
            <lower>-1e+12</lower>
            <upper>1e+12</upper>
            <effort>1e6</effort>
            <velocity>1e6</velocity>
          </limit>
        </axis>
      </joint>
      <plugin filename="gz-sim-thruster-system"
              name="gz::sim::systems::Thruster">
        <joint_name>propeller_joint</joint_name>
        <use_angvel_cmd>true</use_angvel_cmd>
        <velocity_control>true</velocity_control>
        <fluid_density>1000</fluid_density>
        <propeller_diameter>0.2</propeller_diameter>
        <wake_fraction>0.2</wake_fraction>
        <alpha_1>0.8</alpha_1>
        <alpha_2>-0.4</alpha_2>
      </plugin>
    </model>
  </world>
</sdf>)");

  for (const double angVelCmd : {10.0, -10.0})  // rad/s
  {
    Link propeller;
    double thrust{0.0};
    double propellerSpeed{0.0};
    double vehicleSpeed{0.0};
    TestFixture fixture(serverConfig);
    fixture.OnConfigure([&](const Entity &_worldEntity,
        const std::shared_ptr<const sdf::Element> &,
        EntityComponentManager &_ecm, EventManager &)
    {
      const World world(_worldEntity);
      const auto modelEntity = world.ModelByName(_ecm, "sub");
      ASSERT_NE(modelEntity, kNullEntity);
      const Model model(modelEntity);
      const auto propellerEntity = model.LinkByName(_ecm, "propeller");
      ASSERT_NE(propellerEntity, kNullEntity);
      propeller = Link(propellerEntity);
      propeller.EnableVelocityChecks(_ecm);
    });
    fixture.OnPreUpdate([&](const UpdateInfo &, EntityComponentManager &_ecm)
    {
      // The thruster system runs before this hook, and physics clears the
      // wrench after it.
      const auto wrench = _ecm.Component<components::ExternalWorldWrenchCmd>(
          propeller.Entity());
      thrust = wrench ? wrench->Data().force().x() : 0.0;
    });
    fixture.OnPostUpdate([&](const UpdateInfo &,
        const EntityComponentManager &_ecm)
    {
      const auto angularVelocity = propeller.WorldAngularVelocity(_ecm);
      ASSERT_TRUE(angularVelocity);
      propellerSpeed = angularVelocity->X();
      const auto linearVelocity = propeller.WorldLinearVelocity(_ecm);
      ASSERT_TRUE(linearVelocity);
      vehicleSpeed = linearVelocity->X();
    });
    fixture.Finalize();

    transport::Node node;
    auto pub = node.Advertise<msgs::Double>(
        "/model/sub/joint/propeller_joint/cmd_vel");
    ASSERT_TRUE(transport::waitUntil([&]
    {
      return pub.HasConnections();
    }, std::chrono::seconds(3), std::chrono::milliseconds(100)));

    msgs::Double msg;
    msg.set_data(angVelCmd);
    ASSERT_TRUE(pub.Publish(msg));

    // The command arrives asynchronously, so step until it takes effect.
    const int maxSteps{5000};
    int steps{0};
    for (; math::equal(thrust, 0.0) && steps < maxSteps; ++steps)
      fixture.Server()->Run(true, 1, false);
    ASSERT_LT(steps, maxSteps);

    // Same equations as the thruster system, with the values from the world.
    // See Thor I Fossen's  "Guidance and Control of ocean vehicles" p. 95, 246
    auto expectedThrust = [&](double _vehicleSpeed)
    {
      const double thrustCoefficient =
          0.8 - 0.4 * (1 - 0.2) * _vehicleSpeed / (angVelCmd * 0.2);
      return thrustCoefficient * 1000 * std::pow(0.2, 4) *
          std::abs(angVelCmd) * angVelCmd;
    };

    for (int i = 1; i <= 20; ++i)
    {
      fixture.Server()->Run(true, 100, false);
      EXPECT_NEAR(angVelCmd, propellerSpeed, 0.1)
          << angVelCmd << " rad/s, " << i * 100 << " steps";
      EXPECT_NEAR(expectedThrust(vehicleSpeed), thrust, 0.5)
          << angVelCmd << " rad/s, " << i * 100 << " steps";
    }

    // Make sure the vehicle got fast enough to change the thrust coefficient.
    EXPECT_LT(std::abs(expectedThrust(vehicleSpeed)),
        0.75 * std::abs(expectedThrust(0.0)));
  }
}

/////////////////////////////////////////////////
// Commands written to the component should take effect on the next step.
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(ThrusterCmdComponent))
{
  for (const bool useAngVelCmd : {false, true})
  {
    const std::string world =
        useAngVelCmd ? "thruster_ang_vel_cmd.sdf" : "thruster_pid.sdf";
    const std::string topic = useAngVelCmd ?
        "/model/custom/joint/propeller_joint/cmd_vel" :
        "/model/sub/joint/propeller_joint/cmd_thrust";
    SCOPED_TRACE(world);

    auto expectedThrust = [&](double _cmd)
    {
      return useAngVelCmd ?
          0.005 * 950 * std::pow(0.2, 4) * _cmd * _cmd : _cmd;
    };

    ServerConfig serverConfig;
    serverConfig.SetSdfFile(common::joinPaths(
        std::string(PROJECT_SOURCE_PATH), "test", "worlds", world));

    Entity jointEntity{kNullEntity};
    Entity propellerEntity{kNullEntity};
    std::optional<double> cmd;
    double thrust{0.0};
    TestFixture fixture(serverConfig);
    fixture.OnConfigure([&](const Entity &_worldEntity,
        const std::shared_ptr<const sdf::Element> &,
        EntityComponentManager &_ecm, EventManager &)
    {
      const Model model(World(_worldEntity).ModelByName(_ecm, "sub"));
      jointEntity = model.JointByName(_ecm, "propeller_joint");
      ASSERT_NE(jointEntity, kNullEntity);
      propellerEntity = model.LinkByName(_ecm, "propeller");
      ASSERT_NE(propellerEntity, kNullEntity);
    });
    fixture.OnPreUpdate([&](const UpdateInfo &, EntityComponentManager &_ecm)
    {
      const auto wrench = _ecm.Component<components::ExternalWorldWrenchCmd>(
          propellerEntity);
      thrust = wrench ? msgs::Convert(wrench->Data().force()).Length() : 0.0;

      if (cmd)
      {
        // The thruster system runs before this hook, so it reads this on the
        // next step.
        _ecm.SetComponentData<components::ThrusterCmd>(jointEntity, *cmd);
        cmd.reset();
      }
    });
    fixture.Finalize();

    const double tol{1e-6};
    cmd = 100.0;
    fixture.Server()->Run(true, 1, false);
    EXPECT_NEAR(0.0, thrust, tol);
    fixture.Server()->Run(true, 1, false);
    EXPECT_NEAR(expectedThrust(100.0), thrust, tol);
    fixture.Server()->Run(true, 100, false);
    EXPECT_NEAR(expectedThrust(100.0), thrust, tol);

    const double maxCmd{300.0};
    cmd = 5000.0;
    fixture.Server()->Run(true, 2, false);
    EXPECT_NEAR(expectedThrust(maxCmd), thrust, tol);

    transport::Node node;
    auto pub = node.Advertise<msgs::Double>(topic);
    ASSERT_TRUE(transport::waitUntil([&]
    {
      return pub.HasConnections();
    }, std::chrono::seconds(3), std::chrono::milliseconds(100)));

    msgs::Double msg;
    msg.set_data(50.0);
    ASSERT_TRUE(pub.Publish(msg));
    const int maxSteps{5000};
    int steps{0};
    for (; !math::equal(expectedThrust(50.0), thrust, tol) && steps < maxSteps;
         ++steps)
    {
      fixture.Server()->Run(true, 1, false);
    }
    ASSERT_LT(steps, maxSteps);

    cmd = 20.0;
    fixture.Server()->Run(true, 2, false);
    EXPECT_NEAR(expectedThrust(20.0), thrust, tol);
    fixture.Server()->Run(true, 100, false);
    EXPECT_NEAR(expectedThrust(20.0), thrust, tol);

    cmd = math::NAN_D;
    fixture.Server()->Run(true, 2, false);
    EXPECT_NEAR(0.0, thrust, tol);
    cmd = 100.0;
    fixture.Server()->Run(true, 2, false);
    EXPECT_NEAR(expectedThrust(100.0), thrust, tol);
    cmd = 0.0;
    fixture.Server()->Run(true, 2, false);
    EXPECT_NEAR(0.0, thrust, tol);
  }
}

/////////////////////////////////////////////////
TEST_F(ThrusterTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(ThrusterDeadBand))
{
  const std::string ns = "deadband";
  const std::string topic = "/model/" + ns +
      "/joint/propeller_joint/cmd_thrust";
  const std::string db_topic = "/model/" + ns +
      "/joint/propeller_joint/enable_deadband";
  auto world = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "thruster_deadband.sdf");

  // Tolerance is high because the joint command disturbs the vehicle body
  this->TestWorld(world, ns, topic, 0.005, 950, 0.25, 1e-2, 0.2, 0.9, 0.01,
                  false, false, 100.1, 50.0, db_topic);
}
