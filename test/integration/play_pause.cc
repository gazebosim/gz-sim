/*
 * Copyright (C) 2018 Open Source Robotics Foundation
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
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/msgs/world_control_state.pb.h>
#include <gz/msgs/world_stats.pb.h>

#include <gz/transport/Node.hh>
#include "gz/sim/Server.hh"
#include "test_config.hh"  // NOLINT(build/include)

#include "../helpers/EnvTestFixture.hh"
#include "../helpers/Relay.hh"

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

uint64_t kIterations;

/////////////////////////////////////////////////
// Send a world control message.
void worldControl(bool _paused, uint64_t _steps)
{
  std::function<void(const msgs::Boolean &, const bool)> cb =
      [&](const msgs::Boolean &/*_rep*/, const bool _result)
  {
    EXPECT_TRUE(_result);
  };

  msgs::WorldControl req;
  req.set_pause(_paused);
  req.set_multi_step(_steps);
  transport::Node node;
  node.Request("/world/default/control", req, cb);
}

/////////////////////////////////////////////////
// Get the current paused state from the world stats message
void testPaused(bool _paused)
{
  std::condition_variable condition;
  std::mutex mutex;
  transport::Node node;
  bool paused = !_paused;

  std::function<void(const msgs::WorldStatistics &)> cb =
      [&](const msgs::WorldStatistics &_msg)
  {
    std::unique_lock<std::mutex> lock(mutex);
    paused = _msg.paused();
    condition.notify_all();
  };

  std::unique_lock<std::mutex> lock(mutex);
  node.Subscribe("/world/default/stats", cb);
  condition.wait(lock);
  EXPECT_EQ(_paused, paused);
}

/////////////////////////////////////////////////
// Get the current iteration count from the world stats message
uint64_t iterations()
{
  std::condition_variable condition;
  std::mutex mutex;
  transport::Node node;
  uint64_t iterations = 0;

  std::function<void(const msgs::WorldStatistics &)> cb =
      [&](const msgs::WorldStatistics &_msg)
  {
    std::unique_lock<std::mutex> lock(mutex);
    iterations = _msg.iterations();
    condition.notify_all();
  };

  std::unique_lock<std::mutex> lock(mutex);
  node.Subscribe("/world/default/stats", cb);
  condition.wait(lock);
  return iterations;
}

class PlayPause : public InternalFixture<::testing::Test>
{
};

/////////////////////////////////////////////////
TEST_F(PlayPause, PlayPause)
{
  common::Console::SetVerbosity(4);

  ServerConfig serverConfig;
  Server server(serverConfig);
  server.SetUpdatePeriod(1us);

  // Run the server asynchronously
  server.Run(false);

  // The server should start paused.
  testPaused(true);
  EXPECT_EQ(0u, iterations());

  // Unpause the server, and check
  worldControl(false, 0);
  testPaused(false);
  EXPECT_LT(0u, iterations());

  // Pause the server, and check
  worldControl(true, 0);
  testPaused(true);

  // Step forward 1 iteration
  uint64_t iters = iterations();
  worldControl(true, 1);
  EXPECT_EQ(iters + 1u, iterations());
  // The server should be paused after stepping.
  testPaused(true);

  // Step forward 10 iteration
  iters = iterations();
  worldControl(true, 10);
  EXPECT_EQ(iters + 10u, iterations());
  // The server should be paused after stepping.
  testPaused(true);

  // Unpause the server, and check
  worldControl(false, 0);
  testPaused(false);
  EXPECT_GT(iterations(), iters);

  // Stepping while unpaused should not change the pause state
  worldControl(false, 10);
  testPaused(false);
}

/////////////////////////////////////////////////
/// \brief Sends world control requests from inside the simulation loop, so
/// that every request arrives at a known update.
class PendingSteps : public InternalFixture<::testing::Test>
{
  // Documentation inherited
  protected: void SetUp() override
  {
    InternalFixture<::testing::Test>::SetUp();

    this->server = std::make_unique<Server>(ServerConfig());
    this->server->SetUpdatePeriod(1ns);

    this->relay.OnPostUpdate(
      [this](const UpdateInfo &_info, const EntityComponentManager &)
      {
        this->info = _info;

        // Server::Run doesn't count paused updates, so stop it from here.
        if (this->updates >= 100u)
          this->server->Stop();

        const uint64_t update = this->updates++;
        msgs::Boolean rep;
        bool result{false};

        if (update == this->stateOnlyUpdate)
        {
          msgs::WorldControlState req;
          req.mutable_state();
          EXPECT_TRUE(this->node.Request("/world/default/control/state", req,
              5000, rep, result));
          EXPECT_TRUE(result);
        }

        auto it = this->requests.find(update);
        if (it == this->requests.end())
          return;

        EXPECT_TRUE(this->node.Request("/world/default/control", it->second,
            5000, rep, result));
        EXPECT_TRUE(result);
        EXPECT_TRUE(rep.data());
      });
    this->server->AddSystem(this->relay.systemPtr);
  }

  /// \brief Send a request during an update.
  /// \param[in] _update Update in which the request is sent.
  /// \param[in] _pause Value of the pause field.
  /// \param[in] _steps Number of steps to request.
  /// \param[in] _reset True to also reset the world.
  protected: void At(uint64_t _update, bool _pause, unsigned int _steps = 0,
      bool _reset = false)
  {
    msgs::WorldControl req;
    req.set_pause(_pause);
    req.set_multi_step(_steps);
    if (_reset)
      req.mutable_reset()->set_all(true);
    this->requests[_update] = req;
  }

  /// \brief Start paused and run 100 updates.
  protected: void Run()
  {
    this->server->Run(true, 0, true);
  }

  /// \brief Server to test.
  protected: std::unique_ptr<Server> server;

  /// \brief System that sends the requests.
  protected: test::Relay relay;

  /// \brief Node used to send the requests.
  protected: transport::Node node;

  /// \brief Requests to send, by update.
  protected: std::map<uint64_t, msgs::WorldControl> requests;

  /// \brief Update in which a request with a state, but without a
  /// world_control, is sent. By default it's never sent.
  protected: uint64_t stateOnlyUpdate{1000};

  /// \brief Number of updates so far. Paused updates count too.
  protected: uint64_t updates{0};

  /// \brief Info of the latest update.
  protected: UpdateInfo info;
};

/////////////////////////////////////////////////
TEST_F(PendingSteps, StepsRunAndPause)
{
  this->At(0, true, 20);
  this->Run();
  EXPECT_TRUE(this->info.paused);
  EXPECT_EQ(20u, this->info.iterations);
}

/////////////////////////////////////////////////
TEST_F(PendingSteps, OverlappingStepsAddUp)
{
  this->At(0, true, 10);
  this->At(5, true, 10);
  this->Run();
  EXPECT_TRUE(this->info.paused);
  EXPECT_EQ(20u, this->info.iterations);
}

/////////////////////////////////////////////////
TEST_F(PendingSteps, PauseDropsPendingSteps)
{
  this->At(0, true, 20);
  this->At(5, true);
  this->At(10, false);
  this->Run();
  EXPECT_FALSE(this->info.paused);
  EXPECT_GT(this->info.iterations, 20u);
}

/////////////////////////////////////////////////
TEST_F(PendingSteps, ResetDropsPendingSteps)
{
  this->At(0, true, 20);
  this->At(5, true, 0, true);
  this->At(10, false);
  this->Run();
  EXPECT_FALSE(this->info.paused);
  EXPECT_GT(this->info.iterations, 20u);
}

/////////////////////////////////////////////////
TEST_F(PendingSteps, StepsAfterPauseAreExact)
{
  this->At(0, true, 20);
  this->At(5, true);
  this->At(10, true, 3);
  this->Run();
  EXPECT_TRUE(this->info.paused);
  EXPECT_EQ(8u, this->info.iterations);
}

/////////////////////////////////////////////////
TEST_F(PendingSteps, ResetWithStepsStartsOver)
{
  this->At(0, true, 20);
  this->At(5, true, 3, true);
  this->Run();
  EXPECT_TRUE(this->info.paused);
  // Without the leftover steps. The reset update itself uses up one step, so
  // this is not exactly 3.
  EXPECT_GE(3u, this->info.iterations);
}

/////////////////////////////////////////////////
TEST_F(PendingSteps, StateOnlyRequestKeepsPendingSteps)
{
  this->At(0, true, 20);
  this->stateOnlyUpdate = 5;
  this->Run();
  EXPECT_TRUE(this->info.paused);
  EXPECT_EQ(20u, this->info.iterations);
}
