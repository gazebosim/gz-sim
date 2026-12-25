/*
 * Copyright (C) 2019 Open Source Robotics Foundation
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

#include <gz/msgs/magnetometer.pb.h>

#include <chrono>
#include <cstddef>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/math/Vector3.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Magnetometer.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/Pose.hh"
#include "gz/sim/components/Sensor.hh"

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Server.hh"
#include "gz/sim/ServerConfig.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Subscription.hh"

#define TOL 1e-4

using namespace gz;
using namespace sim;

/// \brief Test MagnetometerTest system
class MagnetometerTest : public InternalFixture<::testing::Test>
{
};

std::mutex mutex;
std::vector<msgs::Magnetometer> magnetometerMsgs;

/////////////////////////////////////////////////
void magnetometerCb(const msgs::Magnetometer &_msg)
{
  mutex.lock();
  magnetometerMsgs.push_back(_msg);
  mutex.unlock();
}

/////////////////////////////////////////////////
// The test checks the detected field from a rotated magnetometer
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(MagnetometerTest, GZ_UTILS_TEST_DISABLED_ON_WIN32(RotatedMagnetometer))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/magnetometer.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  const std::string sensorName = "magnetometer_sensor";

  auto topic = "world/magnetometer_sensor/model/magnetometer_model/link/link/"
      "sensor/magnetometer_sensor/magnetometer";

  // subscribe to magnetometer topic
  transport::Node node;
  node.Subscribe(topic, &magnetometerCb);

  // step world and verify magnetometer's detected field
  // Run server
  size_t iters = 200u;
  server.Run(true, iters, false);

  // Check the sensor and the field it measured. Each only visits entities
  // that have all of these components, so we just need to make sure there's
  // exactly one magnetometer.
  auto ecm = server.EcmScope();
  ASSERT_TRUE(ecm.Valid());

  // Hardcoded SDF values
  const math::Vector3d worldMagneticField(0.94, 0.76, -0.12);

  // Make sure we got some readings before comparing against the last one
  {
    std::lock_guard<std::mutex> lock(mutex);
    ASSERT_FALSE(magnetometerMsgs.empty());
  }

  std::size_t sensorCount{0};
  ecm->Each<components::Magnetometer, components::Name,
            components::SensorTopic, components::WorldPose>(
      [&](const Entity &, const components::Magnetometer *,
          const components::Name *_name,
          const components::SensorTopic *_topic,
          const components::WorldPose *_worldPose)
      {
        ++sensorCount;
        EXPECT_EQ(sensorName, _name->Data());
        EXPECT_EQ(topic, _topic->Data());

        const math::Vector3d field =
            _worldPose->Data().Rot().Inverse().RotateVector(
                worldMagneticField);
        mutex.lock();
        EXPECT_NEAR(magnetometerMsgs.back().mutable_field_tesla()->x(),
            field.X(), TOL);
        EXPECT_NEAR(magnetometerMsgs.back().mutable_field_tesla()->y(),
            field.Y(), TOL);
        EXPECT_NEAR(magnetometerMsgs.back().mutable_field_tesla()->z(),
            field.Z(), TOL);
        mutex.unlock();
        return true;
      });
  EXPECT_EQ(1u, sensorCount);
}

/////////////////////////////////////////////////
TEST_F(MagnetometerTest, GeographicFieldWithHeading)
{
  struct TestCase
  {
    int headingDeg;
    int yawDeg;
    math::Vector3d expectedMicrotesla;
  };

  // At (0, 0) the tables give 32 uT, declination -5 deg, inclination -30 deg.
  // Rotate the ENU components by minus the heading, then minus sensor yaw.
  const TestCase cases[] = {
    {0, 0, {-2.415331, 27.607357, 16}},
    {90, 0, {27.607357, 2.415331, 16}},
    {90, 30, {25.116338, -11.711941, 16}}
  };

  for (const auto &test : cases)
  {
    const std::string topic = "/magnetometer_" +
        std::to_string(test.headingDeg) + "_" + std::to_string(test.yawDeg);
    SCOPED_TRACE(topic);
    std::ostringstream world;
    world << R"(
      <sdf version="1.10">
        <world name="magnetometer">
          <plugin filename="gz-sim-physics-system"
                  name="gz::sim::systems::Physics"/>
          <plugin filename="gz-sim-magnetometer-system"
                  name="gz::sim::systems::Magnetometer">
            <use_earth_frame_ned>false</use_earth_frame_ned>
            <use_units_gauss>false</use_units_gauss>
          </plugin>
          <spherical_coordinates>
            <surface_model>EARTH_WGS84</surface_model>
            <world_frame_orientation>ENU</world_frame_orientation>
            <latitude_deg>0</latitude_deg>
            <longitude_deg>0</longitude_deg>
            <elevation>0</elevation>
            <heading_deg>)" << test.headingDeg << R"(</heading_deg>
          </spherical_coordinates>
          <model name="stationary">
            <static>true</static>
            <link name="link">
              <sensor name="mag" type="magnetometer">
                <pose degrees="true">0 0 0 0 0 )" << test.yawDeg << R"(</pose>
                <topic>)" << topic << R"(</topic>
                <always_on>true</always_on>
              </sensor>
            </link>
          </model>
        </world>
      </sdf>)";

    ServerConfig config;
    ASSERT_TRUE(config.SetSdfString(world.str()));
    Server server(config);
    transport::Node node;
    Subscription<msgs::Magnetometer> sub(node, topic, 1);
    ASSERT_TRUE(server.Run(true, 200u, false));
    ASSERT_TRUE(sub.WaitForMessages(1, std::chrono::seconds(5)));

    const auto field = sub.ReadLastMessage().field_tesla();
    const auto expected = test.expectedMicrotesla * 1e-6;
    constexpr double toleranceTesla = 1e-9;
    EXPECT_NEAR(field.x(), expected.X(), toleranceTesla);
    EXPECT_NEAR(field.y(), expected.Y(), toleranceTesla);
    EXPECT_NEAR(field.z(), expected.Z(), toleranceTesla);
  }
}
