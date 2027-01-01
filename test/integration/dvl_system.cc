/*
 * Copyright (C) 2022 Open Source Robotics Foundation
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

/*
 * Development of this module has been funded by the Monterey Bay Aquarium
 * Research Institute (MBARI) and the David and Lucile Packard Foundation
 */

#include <gtest/gtest.h>

#include <gz/common/Filesystem.hh>
#include <gz/math/Vector3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/transport/Node.hh>
#include <gz/utils/ExtraTestMacros.hh>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

#include <gz/msgs/dvl_velocity_tracking.pb.h>
#include <gz/msgs/dvl_tracking_target.pb.h>

#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/rendering/Events.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/TestFixture.hh>

#include "helpers/Subscription.hh"
#include "helpers/TestFixture.hh"
#include "test_config.hh"

using namespace gz;
using namespace std::literals::chrono_literals;

using DVLBeamState = msgs::DVLBeamState;
using DVLTrackingTarget = msgs::DVLTrackingTarget;
using DVLVelocityTracking = msgs::DVLVelocityTracking;

static constexpr double beamInclination{GZ_PI / 6.};
static constexpr math::Vector3d sensorPositionInSFMFrame{0., 0.6, -0.16};

// Account for slight roll and limited resolution
static constexpr double kRangeTolerance{0.2};

//////////////////////////////////////////////////
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(NoTracking))
{
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf");
  TestFixtureWithModel fixture(worldFile, "tethys");

  transport::Node node;
  Subscription<msgs::DVLVelocityTracking> velocitySubscription;
  velocitySubscription.Subscribe(node, "/dvl/velocity", 1);

  fixture.Step(10s);

  ASSERT_TRUE(velocitySubscription.WaitForMessages(9, 10s));

  const msgs::DVLVelocityTracking message =
      velocitySubscription.ReadLastMessage();
  EXPECT_FALSE(message.has_target());
  EXPECT_FALSE(message.has_velocity());
  for (int i = 0; i < message.beams_size(); ++i)
  {
    EXPECT_FALSE(message.beams(i).locked())
        << "Beam #" << message.beams(i).id() << " is locked";
  }
}

//////////////////////////////////////////////////
// The DVL system asks for the frames that it needs, so it does not make the
// Sensors system render on every iteration.
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(RendersOnlyWhenDue))
{
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf");
  sim::TestFixture fixture(worldFile);

  std::atomic<uint64_t> frames{0u};
  common::ConnectionPtr postRenderConn;
  fixture.OnConfigure(
      [&](const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
          sim::EntityComponentManager &, sim::EventManager &_eventMgr)
      {
        // Count the frames without asking for any
        postRenderConn = _eventMgr.Connect<sim::events::OnDemandPostRender>(
            [&frames] { ++frames; });
      }).Finalize();

  transport::Node node;
  Subscription<msgs::DVLVelocityTracking> velocitySubscription;
  velocitySubscription.Subscribe(node, "/dvl/velocity", 1);

  // 10 s in steps of 20 ms, with the DVL updating at 1 Hz
  constexpr uint64_t kIterations{500u};
  ASSERT_TRUE(fixture.Server()->Run(true, kIterations, false));
  ASSERT_TRUE(velocitySubscription.WaitForMessages(9, 10s));

  EXPECT_LT(frames, kIterations / 10u)
      << "The DVL system makes the Sensors system render on every iteration";
}

//////////////////////////////////////////////////
/// \brief bottomless_pit.sdf with its DVL updating at _rate Hz.
static sim::ServerConfig PitWithDvlAt(const std::string &_rate)
{
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf");
  std::ifstream in(worldFile);
  std::string sdf((std::istreambuf_iterator<char>(in)),
                  std::istreambuf_iterator<char>());
  const std::string rate = "<update_rate>1</update_rate>";
  const auto at = sdf.find(rate);
  EXPECT_NE(std::string::npos, at);
  if (at != std::string::npos)
  {
    sdf.replace(at, rate.size(),
        "<update_rate>" + _rate + "</update_rate>");
  }
  sim::ServerConfig config;
  config.SetSdfString(sdf);
  return config;
}

//////////////////////////////////////////////////
// With no subscriber the DVL skips its updates, so it asks for a frame only
// once a second, to find out whether one has subscribed, and not at its
// rate. A subscriber that comes later gets updates at the DVL's rate.
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(AsksForFewFramesWithNoSubscriber))
{
  sim::TestFixture fixture(PitWithDvlAt("10"));

  std::atomic<uint64_t> frames{0u};
  common::ConnectionPtr postRenderConn;
  fixture.OnConfigure(
      [&](const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
          sim::EntityComponentManager &, sim::EventManager &_eventMgr)
      {
        // Count the frames without asking for any
        postRenderConn = _eventMgr.Connect<sim::events::OnDemandPostRender>(
            [&frames] { ++frames; });
      }).Finalize();

  // 10 s in steps of 20 ms, nobody listening: about one frame a second
  // (plus those that create the sensor), not 10
  constexpr uint64_t kIterations{500u};
  ASSERT_TRUE(fixture.Server()->Run(true, kIterations, false));
  EXPECT_LT(frames, 25u) << "The DVL asks for frames that nobody reads";

  // Subscribed now: within a second it notices, then it updates at 10 Hz
  transport::Node node;
  Subscription<msgs::DVLVelocityTracking> velocitySubscription;
  velocitySubscription.Subscribe(node, "/dvl/velocity");
  ASSERT_TRUE(fixture.Server()->Run(true, 150u, false));  // 3 s
  EXPECT_TRUE(velocitySubscription.WaitForMessages(15, 10s));
}

//////////////////////////////////////////////////
// The DVL updates in the iteration in which it is due, not in a later one.
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(UpdatesWhenDue))
{
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf");
  TestFixtureWithModel fixture(worldFile, "tethys");

  transport::Node node;
  Subscription<msgs::DVLVelocityTracking> velocitySubscription;
  velocitySubscription.Subscribe(node, "/dvl/velocity");

  // 10 s in steps of 20 ms, with the DVL updating at 1 Hz
  fixture.Step(10s);
  ASSERT_TRUE(velocitySubscription.WaitForMessages(10, 10s));

  // The first update is when the sensor is created. The simulation does not
  // wait for rendering to start, so that may be after the first due time,
  // and then the next update catches up right away. From then on, one
  // every second, at whole seconds.
  const auto messages = velocitySubscription.ReadMessages();
  std::ostringstream stamps;
  for (const auto &message : messages)
  {
    const auto &stamp = message.header().stamp();
    stamps << " " << stamp.sec() << "." << stamp.nsec() / 1000000 << " s";
  }
  const auto onSchedule = [](const msgs::DVLVelocityTracking &_message)
  {
    const auto &stamp = _message.header().stamp();
    return stamp.sec() > 0 && stamp.nsec() == 0;
  };
  const auto first =
      std::find_if(messages.begin(), messages.end(), onSchedule);
  ASSERT_NE(messages.end(), first) << "No update at a whole second:"
                                   << stamps.str();
  EXPECT_LE(std::distance(messages.begin(), first), 2) << stamps.str();
  EXPECT_GE(std::distance(first, messages.end()), 5) << stamps.str();
  for (auto it = first; it != messages.end(); ++it)
  {
    const auto &stamp = it->header().stamp();
    EXPECT_EQ(0, stamp.nsec())
        << "Update at " << stamp.sec() << " s " << stamp.nsec() << " ns:"
        << stamps.str();
  }
}

//////////////////////////////////////////////////
// Once the DVL is removed, with its vehicle, no frame is asked for: before,
// its last due time kept asking for one on every iteration.
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(ARemovedSensorAsksForNoFrames))
{
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf");
  sim::TestFixture fixture(worldFile);

  // Removed at iteration 150; frames counted from iteration 200
  constexpr uint64_t kRemoveAt{150u};
  constexpr uint64_t kCountFrom{200u};
  std::atomic<bool> counting{false};
  std::atomic<uint64_t> frames{0u};
  common::ConnectionPtr postRenderConn;
  fixture.OnConfigure(
      [&](const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
          sim::EntityComponentManager &, sim::EventManager &_eventMgr)
      {
        postRenderConn = _eventMgr.Connect<sim::events::OnDemandPostRender>(
            [&] { if (counting) ++frames; });
      }).OnPreUpdate(
      [&](const sim::UpdateInfo &_info, sim::EntityComponentManager &_ecm)
      {
        if (_info.iterations == kRemoveAt)
        {
          const sim::Entity tethys = _ecm.EntityByComponents(
              sim::components::Model(), sim::components::Name("tethys"));
          ASSERT_NE(sim::kNullEntity, tethys);
          _ecm.RequestRemoveEntity(tethys, true);
        }
        counting = _info.iterations >= kCountFrom;
      }).Finalize();

  transport::Node node;
  Subscription<msgs::DVLVelocityTracking> velocitySubscription;
  velocitySubscription.Subscribe(node, "/dvl/velocity", 1);

  constexpr uint64_t kIterations{700u};
  ASSERT_TRUE(fixture.Server()->Run(true, kIterations, false));
  // It worked before it was removed
  EXPECT_TRUE(velocitySubscription.WaitForMessages(1, 5s));
  EXPECT_LT(frames, (kIterations - kCountFrom) / 10u)
      << "A removed DVL makes the Sensors system render on every iteration";
}

//////////////////////////////////////////////////
// A DVL that can't be created (here, without its <gz:dvl> block) asks for no
// frames: before, the simulation waited for its first update on every
// iteration, forever.
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(ABrokenSensorAsksForNoFrames))
{
  std::ifstream in(common::joinPaths(std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf"));
  std::stringstream world;
  world << in.rdbuf();
  std::string worldSdf = world.str();
  const auto begin = worldSdf.find("<gz:dvl>");
  const auto end = worldSdf.find("</gz:dvl>");
  ASSERT_NE(std::string::npos, begin);
  ASSERT_NE(std::string::npos, end);
  worldSdf.erase(begin, end + std::string("</gz:dvl>").size() - begin);
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_BINARY_PATH), "test", "broken_dvl.sdf");
  std::ofstream(worldFile) << worldSdf;

  sim::TestFixture fixture(worldFile);
  std::atomic<uint64_t> frames{0u};
  common::ConnectionPtr postRenderConn;
  fixture.OnConfigure(
      [&](const sim::Entity &, const std::shared_ptr<const sdf::Element> &,
          sim::EntityComponentManager &, sim::EventManager &_eventMgr)
      {
        postRenderConn = _eventMgr.Connect<sim::events::OnDemandPostRender>(
            [&frames] { ++frames; });
      }).Finalize();

  constexpr uint64_t kIterations{500u};
  ASSERT_TRUE(fixture.Server()->Run(true, kIterations, false));
  EXPECT_LT(frames, kIterations / 10u)
      << "A DVL that could not be created makes the Sensors system render "
      << "on every iteration";
}

//////////////////////////////////////////////////
// A world with a DVL that starts paused keeps iterating: paused iterations
// all have the same simulation time.
TEST(DVLTest, GZ_UTILS_TEST_DISABLED_ON_MAC(APausedWorldKeepsIterating))
{
  const std::string worldFile = common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test",
      "worlds", "bottomless_pit.sdf");
  sim::TestFixture fixture(worldFile);

  std::atomic<uint64_t> iterations{0u};
  fixture.OnPostUpdate(
      [&](const sim::UpdateInfo &, const sim::EntityComponentManager &)
      {
        ++iterations;
      }).Finalize();

  transport::Node node;
  Subscription<msgs::DVLVelocityTracking> velocitySubscription;
  velocitySubscription.Subscribe(node, "/dvl/velocity", 1);

  // Not blocking, so that a deadlock fails the test instead of hanging it
  ASSERT_TRUE(fixture.Server()->Run(false, 0, true));
  // The first update, once rendering has started
  EXPECT_TRUE(velocitySubscription.WaitForMessages(1, 20s));
  const uint64_t before = iterations;
  for (int i = 0; i < 100 && iterations < before + 10u; ++i)
    std::this_thread::sleep_for(50ms);
  EXPECT_GE(iterations, before + 10u) << "The paused simulation is blocked";
  fixture.Server()->Stop();
}
