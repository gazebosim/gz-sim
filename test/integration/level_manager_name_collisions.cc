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

#include <gtest/gtest.h>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/stringmsg.pb.h>

#include <string>
#include <tuple>

#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "gz/sim/components/ParentEntity.hh"
#include "gz/sim/components/Performer.hh"
#include "gz/sim/Server.hh"

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Relay.hh"

using namespace gz;
using namespace sim;

/// \brief Test with the names of the performer and the level as parameters.
class LevelManagerNameCollisions : public InternalFixture<
  ::testing::TestWithParam<std::tuple<std::string, std::string>>>
{
};

/////////////////////////////////////////////////
// See https://github.com/gazebosim/gz-sim/issues/4493
TEST_P(LevelManagerNameCollisions, GZ_UTILS_TEST_DISABLED_ON_WIN32(Load))
{
  const auto &[performer, level] = GetParam();
  ServerConfig serverConfig;
  serverConfig.SetUseLevels(true);
  // The light keeps the default level from being empty, in which case all the
  // models would be loaded before the performers.
  serverConfig.SetSdfString(R"(<sdf version="1.9"><world name="test_world">
    <plugin filename="gz-sim-scene-broadcaster-system"
      name="gz::sim::systems::SceneBroadcaster"/>
    <light type="point" name="light"/>
    <model name="robot"><static>1</static><link name="robot"/></model>
    <model name="tile"><static>1</static><link name="link"/></model>
    <plugin name="gz::sim" filename="dummy">
      <performer name=")" + performer + R"(">
        <ref>robot</ref>
        <geometry><box><size>1 1 1</size></box></geometry>
      </performer>
      <level name=")" + level + R"(">
        <geometry><box><size>10 10 10</size></box></geometry>
        <ref>tile</ref>
      </level>
    </plugin>
  </world></sdf>)");
  Server server(serverConfig);

  int performers{0};
  test::Relay testSystem;
  testSystem.OnPostUpdate(
    [&](const UpdateInfo &, const EntityComponentManager &_ecm)
    {
      performers = 0;
      const Entity robot = _ecm.EntityByComponents(
          components::Model(), components::Name("robot"));
      EXPECT_NE(kNullEntity, robot);
      EXPECT_NE(kNullEntity, _ecm.EntityByComponents(
          components::Model(), components::Name("tile")));
      _ecm.Each<components::Performer, components::ParentEntity>(
        [&](const Entity &, const components::Performer *,
            const components::ParentEntity *_parent) -> bool
        {
          EXPECT_EQ(robot, _parent->Data());
          ++performers;
          return true;
        });
    });
  server.AddSystem(testSystem.systemPtr);
  server.Run(true, 3, false);
  EXPECT_EQ(1, performers);

  // Only models and actors can become performers.
  transport::Node node;
  msgs::StringMsg req;
  req.set_data("test_world");
  msgs::Boolean rep;
  bool result{false};
  EXPECT_TRUE(node.Request("/world/test_world/level/set_performer",
      req, 5000, rep, result));
  server.Run(true, 3, false);
  EXPECT_EQ(1, performers);
}

INSTANTIATE_TEST_SUITE_P(Names, LevelManagerNameCollisions, ::testing::Values(
    std::make_tuple("perf", "level"),
    std::make_tuple("robot", "level"),
    std::make_tuple("tile", "level"),
    std::make_tuple("perf", "robot"),
    std::make_tuple("perf", "tile")));
