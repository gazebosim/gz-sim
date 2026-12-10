/*
 * Copyright (C) 2023 Open Source Robotics Foundation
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
#include <gz/msgs/world_control.pb.h>

#include <chrono>
#include <string>

#include <gz/common/Filesystem.hh>
#include <gz/math/Pose3.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/Server.hh"
#include "gz/sim/ServerConfig.hh"
#include "gz/sim/Util.hh"
#include "gz/sim/components/Model.hh"
#include "gz/sim/components/Name.hh"
#include "helpers/EnvTestFixture.hh"

using namespace gz;
namespace components = gz::sim::components;

class PythonSystemLoaderTest : public InternalFixture<::testing::Test>
{
  /// \brief Get the world pose of a model from the server's ECM.
  /// \param[in] _server Server instance.
  /// \param[in] _modelName Name of the model.
  /// \return World pose of the model.
  protected: math::Pose3d ModelWorldPose(
      sim::Server &_server, const std::string &_modelName)
  {
    auto ecm = _server.EcmScope();
    EXPECT_TRUE(ecm.Valid());
    if (!ecm.Valid())
      return math::Pose3d::Zero;

    auto model = ecm->EntityByComponents(
        components::Model(), components::Name(_modelName));
    EXPECT_NE(sim::kNullEntity, model);
    if (model == sim::kNullEntity)
      return math::Pose3d::Zero;

    return sim::worldPose(model, *ecm);
  }
};

/////////////////////////////////////////////////
void worldReset()
{
  gz::msgs::WorldControl req;
  gz::msgs::Boolean rep;
  req.mutable_reset()->set_all(true);
  transport::Node node;

  unsigned int timeout = 1000;
  bool result;
  bool executed =
    node.Request("/world/default/control", req, timeout, rep, result);

  ASSERT_TRUE(executed);
  ASSERT_TRUE(result);
  ASSERT_TRUE(rep.data());
}

/////////////////////////////////////////////////
TEST_F(PythonSystemLoaderTest,
       GZ_UTILS_TEST_DISABLED_ON_WIN32(LoadMultipleSystems))
{
  common::setenv("GZ_SIM_SYSTEM_PLUGIN_PATH",
                 common::joinPaths(std::string(PROJECT_SOURCE_PATH), "python",
                                   "test", "plugins"));

  sim::ServerConfig serverConfig;
  serverConfig.SetSdfFile(common::joinPaths(std::string(PROJECT_SOURCE_PATH),
      "test", "worlds", "python_system_loader.sdf"));

  sim::Server server(serverConfig);
  using namespace std::chrono_literals;
  server.SetUpdatePeriod(1ns);

  server.Run(true, 1, false);
  EXPECT_EQ(math::Pose3d(0, 0, 10, 0, 0, 0),
      this->ModelWorldPose(server, "box"));

  server.RunOnce(true);

  worldReset();
  server.Run(true, 400, false);
  EXPECT_NEAR(10.0, this->ModelWorldPose(server, "box").X(), 1e-3);
}
