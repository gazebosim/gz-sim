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

#include <gz/msgs/image.pb.h>

#include <mutex>
#include <set>
#include <string>

#include <gz/common/Filesystem.hh>
#include <gz/transport/Node.hh>

#include "gz/sim/Server.hh"
#include "test_config.hh"

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/SkyTestCube.hh"

using namespace gz;

std::mutex mutex;
int cbCount = 0;
/// \brief Faces the camera pixels show, -1 for none of them.
std::set<int> faces;

//////////////////////////////////////////////////
/// The camera looks straight up at a sky whose cubemap file doesn't
/// exist: it sees the default sky.
class CameraSensorSkyCubemapMissingFixture :
  public InternalFixture<InternalFixture<::testing::Test>>
{
};

/////////////////////////////////////////////////
void cameraCb(const msgs::Image &_msg)
{
  ASSERT_EQ(msgs::PixelFormatType::RGB_INT8, _msg.pixel_format_type());
  std::lock_guard<std::mutex> lock(mutex);
  for (unsigned int y = 0; y < _msg.height(); ++y)
  {
    for (unsigned int x = 0; x < _msg.width(); ++x)
    {
      faces.insert(SkyTestCubeFace(reinterpret_cast<const unsigned char *>(
          _msg.data().data()) + y * _msg.step() + x * 3, 3));
    }
  }
  cbCount++;
}

/////////////////////////////////////////////////
TEST_F(CameraSensorSkyCubemapMissingFixture, DefaultSky)
{
  const auto sdfFile = common::joinPaths(std::string(PROJECT_SOURCE_PATH),
    "test", "worlds", "camera_sensor_sky_cubemap_missing.sdf");
  sim::ServerConfig serverConfig;
  serverConfig.SetSdfFile(sdfFile);
  // By default the unresolved URI is an SDF error that stops the server.
  // Keep loading to check what the rendering scene does with it.
  serverConfig.SetBehaviorOnSdfErrors(
      sim::ServerConfig::SdfErrorBehavior::CONTINUE_LOADING);
  sim::Server server(serverConfig);

  transport::Node node;
  node.Subscribe("/camera", &cameraCb);

  server.Run(true, 100, false);

  for (int i = 0; i < 100; ++i)
  {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (cbCount > 0)
        break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  std::lock_guard<std::mutex> lock(mutex);
  ASSERT_GE(cbCount, 1);
  // no pixel shows a face of the test cubemap
  EXPECT_EQ(std::set<int>{-1}, faces);
}
