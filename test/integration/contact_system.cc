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

#include <gz/msgs/contacts.pb.h>

#include <cmath>
<<<<<<< HEAD
=======
#include <map>
#include <mutex>
#include <string>
#include <vector>
>>>>>>> 5c5a40e (Fix contact system test thread safety (#4403))
#include <thread>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/Server.hh"
#include "gz/sim/SystemLoader.hh"
#include "gz/sim/components/Collision.hh"
#include "gz/sim/components/ContactSensorData.hh"
#include "gz/sim/components/Name.hh"
#include "test_config.hh"

#include "plugins/MockSystem.hh"
#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Relay.hh"
#include "../helpers/Subscription.hh"
#include "../helpers/Util.hh"

using namespace gz;
using namespace sim;

class ContactSystemTest : public InternalFixture<::testing::Test>
{
};

/////////////////////////////////////////////////
bool validMultipleCollisionContacts(const msgs::Contacts &_contacts)
{
  if (_contacts.contact_size() != 4)
    return false;

  for (const auto &contact : _contacts.contact())
  {
    if (contact.position_size() != 1)
      return false;

    if (std::abs(std::abs(contact.position(0).x()) - 0.25) > 5e-2 ||
        std::abs(std::abs(contact.position(0).y()) - 1.0) > 5e-2 ||
        std::abs(contact.position(0).z() - 1.0) > 5e-2)
    {
      return false;
    }

    const bool entityNameFound =
      contact.collision1().name() ==
      "contact_model::link::collision_sphere1" ||
      contact.collision1().name() ==
      "contact_model::link::collision_sphere2";
    if (!entityNameFound)
      return false;
  }

  return true;
}

/////////////////////////////////////////////////
bool contactsFromEcm(const EntityComponentManager &_ecm,
    msgs::Contacts &_contacts)
{
  _contacts.Clear();

  for (const auto &collisionName :
       {"collision_sphere1", "collision_sphere2"})
  {
    const auto collision = _ecm.EntityByComponents(
        components::Collision(), components::Name(collisionName));
    if (kNullEntity == collision)
      return false;

    const auto contactData =
        _ecm.Component<components::ContactSensorData>(collision);
    if (nullptr == contactData)
      return false;

    for (const auto &contact : contactData->Data().contact())
      *_contacts.add_contact() = contact;
  }

  return true;
}

/////////////////////////////////////////////////
// This test verifies that colliding entity names are populated in
// the contact points message.
TEST_F(ContactSystemTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(EnableCollidingEntityNames))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/contact_with_entity_names.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  using namespace std::chrono_literals;
  server.SetUpdatePeriod(1ns);

  // subscribe to contacts topic
  transport::Node node;
  Subscription<msgs::Contacts> contactSub(
      node, "/test_multiple_collisions", 1u);

  // Run server
  size_t iters = 1000;
  server.Run(true, iters, false);
  ASSERT_TRUE(contactSub.WaitForStamp(1000ms));

  // "contact_model" has one contact sensor, but the sensor uses two collisions
  // as sensors. Therefore, once the "contact_model" model has fallen and has
  // stabilized, we expect that each collision will have 1 contact point.
  const auto lastContacts = contactSub.Last();
  EXPECT_EQ(4, lastContacts.contact_size());

  for (const auto &contact : lastContacts.contact())
  {
    ASSERT_EQ(1, contact.position_size());
    bool entityNameFound =
      contact.collision1().name() ==
      "contact_model::link::collision_sphere1" ||
      contact.collision1().name() ==
      "contact_model::link::collision_sphere2";
    EXPECT_TRUE(entityNameFound);
  }

  // Remove the colliding boxes and check that contacts are no longer generated.
  server.RequestRemoveEntity("box1");
  server.RequestRemoveEntity("box2");
  // Step 1001 removes bodies after Physics::Step; steps 1002..1011 emit none.
  server.Run(true, 11, false);
  EXPECT_FALSE(contactSub.WaitForStamp(1002ms, 100ms));
}

/////////////////////////////////////////////////
// This test verifies that colliding entity names are not populated in
// the contact points message.
TEST_F(ContactSystemTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(DisableCollidingEntityNames))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/contact_without_entity_names.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  using namespace std::chrono_literals;
  server.SetUpdatePeriod(1ns);

  // subscribe to contacts topic
  transport::Node node;
  Subscription<msgs::Contacts> contactSub(
      node, "/test_multiple_collisions", 1u);

  // Run server
  size_t iters = 1000;
  server.Run(true, iters, false);
  ASSERT_TRUE(contactSub.WaitForStamp(1000ms));

  // "contact_model" has one contact sensor, but the sensor uses two collisions
  // as sensors. Therefore, once the "contact_model" model has fallen and has
  // stabilized, we expect that each collision will have 1 contact point.
  const auto lastContacts = contactSub.Last();
  EXPECT_EQ(4, lastContacts.contact_size());

  for (const auto &contact : lastContacts.contact())
  {
    ASSERT_EQ(1, contact.position_size());
    bool entityNameEmpty =
      contact.collision1().name().empty();
    EXPECT_TRUE(entityNameEmpty);
  }

  // Remove the colliding boxes and check that contacts are no longer generated.
  server.RequestRemoveEntity("box1");
  server.RequestRemoveEntity("box2");
  // Step 1001 removes bodies after Physics::Step; steps 1002..1011 emit none.
  server.Run(true, 11, false);
  EXPECT_FALSE(contactSub.WaitForStamp(1002ms, 100ms));
}

/////////////////////////////////////////////////
// The test checks that contacts are published by the contact system
// See https://github.com/gazebosim/gz-sim/issues/1175
TEST_F(ContactSystemTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(MultipleCollisionsAsContactSensors))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/contact.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  using namespace std::chrono_literals;
  server.SetUpdatePeriod(1ns);

  // subscribe to contacts topic
  transport::Node node;
  Subscription<msgs::Contacts> contactSub(
      node, "/test_multiple_collisions", 1u);

  // Run server
  size_t iters = 1000;
  server.Run(true, iters, false);
  ASSERT_TRUE(contactSub.WaitForStamp(1000ms));

  // "contact_model" has one contact sensor, but the sensor uses two collisions
  // as sensors. Therefore, once the "contact_model" model has fallen and has
  // stabilized, we expect that each collision will have 1 contact point.
  const auto lastContacts = contactSub.Last();
  EXPECT_EQ(4, lastContacts.contact_size());

  // It is easy to determine the contact points because the sphere falls and
  // rests on the edges of the boxes. The position of the boxes is symmetric
  // about the centers of the spheres, thus, the points of contact in each
  // axis only differ by their signs
  for (const auto &contact : lastContacts.contact())
  {
    ASSERT_EQ(1, contact.position_size());
    EXPECT_NEAR(0.25, std::abs(contact.position(0).x()), 5e-2);
    EXPECT_NEAR(1, std::abs(contact.position(0).y()), 5e-2);
    EXPECT_NEAR(1, contact.position(0).z(), 5e-2);
    bool entityNameFound =
      contact.collision1().name() ==
      "contact_model::link::collision_sphere1" ||
      contact.collision1().name() ==
      "contact_model::link::collision_sphere2";
    EXPECT_TRUE(entityNameFound);
  }

  // Remove the colliding boxes and check that contacts are no longer generated.
  server.RequestRemoveEntity("box1");
  server.RequestRemoveEntity("box2");
  // Step 1001 removes bodies after Physics::Step; steps 1002..1011 emit none.
  server.Run(true, 11, false);
  EXPECT_FALSE(contactSub.WaitForStamp(1002ms, 100ms));
}

/////////////////////////////////////////////////
TEST_F(ContactSystemTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(ResetRestoresEarlyContacts))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/contact.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  using namespace std::chrono_literals;
  server.SetUpdatePeriod(1ns);

  msgs::Contacts contacts;
  test::Relay contactDataRecorder;
  contactDataRecorder.OnPostUpdate(
      [&](const UpdateInfo &, const EntityComponentManager &_ecm)
      {
        contactsFromEcm(_ecm, contacts);
      });
  server.AddSystem(contactDataRecorder.systemPtr);

  auto waitForContacts =
      [&server, &contacts]()
      {
        return test::StepUntil(server, 2000, [&]
        {
          return validMultipleCollisionContacts(contacts);
        });
      };

  ASSERT_TRUE(waitForContacts());

  server.ResetAll();

  contacts.Clear();
  ASSERT_TRUE(waitForContacts());
}

/////////////////////////////////////////////////
// The test checks that contacts are published with
// the correct extraContactData for both colliding bodies
TEST_F(ContactSystemTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(ExtraContactData))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/contact_extra_data.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);
  EXPECT_FALSE(server.Running());
  EXPECT_FALSE(*server.Running(0));

  using namespace std::chrono_literals;
  server.SetUpdatePeriod(1ns);

  // subscribe to contacts topics on both colliding bodies
  transport::Node node;
  Subscription<msgs::Contacts> contactSub(
      node, "/test_extra_collision_data", 1u);
  Subscription<msgs::Contacts> groundContactSub(
      node, "/test_extra_collision_data_ground", 1u);

  // Run server for 10 iters to ensure
  // contact solver has converged
  size_t iters = 10;
  server.Run(true, iters, false);
  ASSERT_TRUE(contactSub.WaitForStamp(10ms));
  ASSERT_TRUE(groundContactSub.WaitForStamp(10ms));

  auto checkContacts = [](const msgs::Contacts &_contacts,
                          double _expectedForceZ,
                          double _expectedNormalZ)
  {
    ASSERT_EQ(1, _contacts.contact_size());

    // The sphere weighs 1kg and gravity is set to 9.81 m/s^2.
    // Hence the contact force magnitude should be m*g = 9.81 N
    // along the z-axis, equal and opposite on body 1 and body 2,
    // with zero torques and normal aligned with the force on body 1.
    for (const auto &contact : _contacts.contact())
    {
      ASSERT_EQ(1, contact.wrench_size());
      ASSERT_EQ(1, contact.normal_size());
      ASSERT_EQ(1, contact.depth_size());

      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_1_wrench().force().x(),
                  5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_1_wrench().force().y(),
                  5e-2);
      EXPECT_NEAR(_expectedForceZ,
                  contact.wrench().Get(0).body_1_wrench().force().z(), 5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_1_wrench().torque().x(),
                  5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_1_wrench().torque().y(),
                  5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_1_wrench().torque().z(),
                  5e-2);

      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_2_wrench().force().x(),
                  5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_2_wrench().force().y(),
                  5e-2);
      EXPECT_NEAR(-_expectedForceZ,
                  contact.wrench().Get(0).body_2_wrench().force().z(), 5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_2_wrench().torque().x(),
                  5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_2_wrench().torque().y(),
                  5e-2);
      EXPECT_NEAR(0.0, contact.wrench().Get(0).body_2_wrench().torque().z(),
                  5e-2);

      EXPECT_NEAR(0.0, contact.normal().Get(0).x(), 5e-2);
      EXPECT_NEAR(0.0, contact.normal().Get(0).y(), 5e-2);
      EXPECT_NEAR(_expectedNormalZ, contact.normal().Get(0).z(), 5e-2);

      EXPECT_GE(contact.depth().Get(0), 0.0);
    }
  };

  const auto sphereContacts = contactSub.Last();
  const auto groundContacts = groundContactSub.Last();

  checkContacts(sphereContacts, 9.81, 1.0);
  checkContacts(groundContacts, -9.81, -1.0);

  EXPECT_EQ(sphereContacts.contact(0).collision1().id(),
            groundContacts.contact(0).collision2().id());
  EXPECT_EQ(sphereContacts.contact(0).collision2().id(),
            groundContacts.contact(0).collision1().id());
}

TEST_F(ContactSystemTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(RemoveContactSensor))
{
  // Start server
  ServerConfig serverConfig;
  const auto sdfFile = std::string(PROJECT_SOURCE_PATH) +
    "/test/worlds/contact.sdf";
  serverConfig.SetSdfFile(sdfFile);

  Server server(serverConfig);

  using namespace std::chrono_literals;

  // subscribe to contacts topic
  transport::Node node;
  Subscription<msgs::Contacts> contactSub(
      node, "/test_multiple_collisions", 1u);

  // Run server for a few iterations before removing sensor
  server.Run(true, 1000, false);
  ASSERT_TRUE(contactSub.WaitForStamp(1000ms));

  // Remove the contact sensor and check that contacts are no longer generated.
  server.RequestRemoveEntity("sensor_contact");
  // Run once to remove entities (step 1001; Contact removes sensors after
  // Publish)
  server.Run(true, 1, false);

  auto sensorEntity = server.EntityByName("sensor_contact");
  EXPECT_EQ(std::nullopt, sensorEntity);

  server.Run(true, 10, false);
  EXPECT_FALSE(contactSub.WaitForStamp(1002ms, 100ms));
}
