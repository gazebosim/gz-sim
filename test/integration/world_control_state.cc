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

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/serialized_map.pb.h>
#include <gz/msgs/world_control_state.pb.h>

#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"

#include "gz/sim/EntityComponentManager.hh"
#include "gz/sim/Server.hh"
#include "test_config.hh"  // NOLINT(build/include)

#include "../helpers/EnvTestFixture.hh"

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

class WorldControlState : public InternalFixture<::testing::Test>
{
};

/////////////////////////////////////////////////
TEST_F(WorldControlState, GZ_UTILS_TEST_DISABLED_ON_WIN32(SetState))
{
  common::Console::SetVerbosity(4);

  ServerConfig serverConfig;
  Server server(serverConfig);
  server.SetUpdatePeriod(1us);
  transport::Node node;

  bool received = false;
  std::function<void(const msgs::SerializedStepMap &)> cb =
      [&](const msgs::SerializedStepMap &_res)
  {
    if (_res.stats().iterations() == 1)
    {
      EntityComponentManager localEcm;
      localEcm.SetState(_res.state());
      Entity entity = localEcm.CreateEntity();
      localEcm.CreateComponent(entity, components::Name("box"));

      msgs::WorldControlState req;
      req.mutable_state()->CopyFrom(localEcm.State());

      std::function<void(const gz::msgs::Boolean &, const bool)> cb2 =
          [](const gz::msgs::Boolean &/*_rep*/, const bool _result)
          {
            if (!_result)
              gzerr << "Error sharing WorldControl info with the server.\n";
          };
      node.Request("/world/default/control/state", req, cb2);
    }
    received = true;
  };

  EXPECT_TRUE(node.Subscribe("/world/default/state", cb));

  // Run the server once
  server.RunOnce(false);

  // Before the state update request, there should be no entity named "box"
  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());
    EXPECT_TRUE(
        ecm->EntitiesByComponents(components::Name("box")).empty());
  }

  // Wait for the state cb to take place
  unsigned int sleep = 0u;
  unsigned int maxSleep = 30u;
  while (!received && sleep++ < maxSleep)
    GZ_SLEEP_MS(100);

  // Run again, and the server should now find an entity with the name "box"
  server.RunOnce(false);

  {
    auto ecm = server.EcmScope();
    ASSERT_TRUE(ecm.Valid());
    EXPECT_EQ(1u,
        ecm->EntitiesByComponents(components::Name("box")).size());
  }
}

/////////////////////////////////////////////////
TEST_F(WorldControlState,
    GZ_UTILS_TEST_DISABLED_ON_WIN32(StateOnlyRequestPreservesPause))
{
  ServerConfig serverConfig;
  Server server(serverConfig);
  transport::Node node;

  ASSERT_TRUE(server.SetPaused(true));
  ASSERT_TRUE(server.Paused().has_value());
  EXPECT_TRUE(server.Paused().value());

  EntityComponentManager localEcm;
  Entity entity = kNullEntity;
  bool stateApplied = false;
  test::Relay testSystem;
  testSystem.OnUpdate([&](const UpdateInfo &,
      EntityComponentManager &_ecm)
    {
      if (entity == kNullEntity)
      {
        localEcm.CopyFrom(_ecm);
        return;
      }
      const auto name = _ecm.Component<components::Name>(entity);
      stateApplied = name && name->Data() == "state_only_entity";
    });
  ASSERT_TRUE(server.AddSystem(testSystem.systemPtr).value_or(false));
  ASSERT_TRUE(server.RunOnce(true));
  entity = localEcm.CreateEntity();
  ASSERT_NE(entity, kNullEntity);
  localEcm.CreateComponent(entity, components::Name("state_only_entity"));

  msgs::WorldControlState req;
  req.mutable_state()->CopyFrom(localEcm.State({entity}));
  msgs::Boolean rep;
  bool result = false;
  constexpr unsigned int timeout = 5000;
  ASSERT_TRUE(node.Request(
      "/world/default/control/state", req, timeout, rep, result));
  ASSERT_TRUE(result);
  ASSERT_TRUE(rep.data());

  // Process the state-only request while staying paused. The request must not
  // create an implicit WorldControl with the protobuf default pause=false.
  ASSERT_TRUE(server.RunOnce(true));
  EXPECT_TRUE(stateApplied);
  ASSERT_TRUE(server.Paused().has_value());
  EXPECT_TRUE(server.Paused().value());
}

/////////////////////////////////////////////////
TEST_F(WorldControlState,
    GZ_UTILS_TEST_DISABLED_ON_WIN32(ExplicitWorldControlCanUnpause))
{
  ServerConfig serverConfig;
  Server server(serverConfig);
  transport::Node node;

  ASSERT_TRUE(server.SetPaused(true));
  msgs::WorldControlState req;
  req.mutable_world_control()->set_pause(false);
  msgs::Boolean rep;
  bool result = false;
  constexpr unsigned int timeout = 5000;
  ASSERT_TRUE(node.Request(
      "/world/default/control/state", req, timeout, rep, result));
  ASSERT_TRUE(result);
  ASSERT_TRUE(rep.data());

  ASSERT_TRUE(server.RunOnce(true));
  ASSERT_TRUE(server.Paused().has_value());
  EXPECT_FALSE(server.Paused().value());
}
