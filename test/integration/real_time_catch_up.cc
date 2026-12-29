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

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>

#include <gz/utils/ExtraTestMacros.hh>

#include "gz/sim/Server.hh"
#include "gz/sim/ServerConfig.hh"
#include "gz/sim/System.hh"

using namespace gz;
using namespace sim;
using namespace std::chrono_literals;

namespace
{
/// \brief A world stepping 1 ms at real time.
/// \param[in] _catchUp Text of <real_time_catch_up>; none if empty.
std::string World(const std::string &_catchUp)
{
  const std::string policies = _catchUp.empty() ? "" :
      "<gz:policies><real_time_catch_up>" + _catchUp +
      "</real_time_catch_up></gz:policies>";
  return R"(<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="catch_up">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>)" + policies + R"(
  </world>
</sdf>)";
}

/// \brief Makes some iterations late: every _every iterations, one takes
/// _stall, like a step that waits for a frame.
class Stall : public System, public ISystemPreUpdate
{
  public: Stall(unsigned int _every, std::chrono::milliseconds _stall,
                std::optional<uint64_t> _once = std::nullopt)
      : every(_every), stall(_stall), once(_once) {}

  public: void PreUpdate(const UpdateInfo &_info,
                         EntityComponentManager &) override
  {
    if (_info.paused)
      return;
    if (this->once ? _info.iterations == *this->once :
        _info.iterations % this->every == 0)
    {
      std::this_thread::sleep_for(this->stall);
    }
  }

  private: unsigned int every;
  private: std::chrono::milliseconds stall;
  private: std::optional<uint64_t> once;
};

/// \brief Real time factor of _iterations steps of 1 ms with a system.
/// \param[in] _catchUp Text of <real_time_catch_up>; none if empty.
double RealTimeFactor(const std::string &_catchUp,
                      std::shared_ptr<System> _system,
                      uint64_t _iterations)
{
  ServerConfig config;
  config.SetSdfString(World(_catchUp));
  Server server(config);
  EXPECT_TRUE(server.AddSystem(_system).value_or(false));

  const auto start = std::chrono::steady_clock::now();
  EXPECT_TRUE(server.Run(true, _iterations, false));
  const std::chrono::duration<double> wall =
      std::chrono::steady_clock::now() - start;
  return _iterations * 1e-3 / wall.count();
}
}  // namespace

// These tests measure wall clock time: they run alone (RUN_SERIAL).

//////////////////////////////////////////////////
// Every 10th step takes 4 ms. The steps fit in real time on average, but
// each late step loses 3 ms unless the next ones make them up.
TEST(RealTimeCatchUp, GZ_UTILS_TEST_DISABLED_ON_WIN32(MakesUpLateSteps))
{
  const double dropped =
      RealTimeFactor("", std::make_shared<Stall>(10, 4ms), 2000);
  EXPECT_LT(dropped, 0.9) << "Late steps should lose time by default";

  const double madeUp =
      RealTimeFactor("0.1", std::make_shared<Stall>(10, 4ms), 2000);
  EXPECT_GT(madeUp, 0.95);
  EXPECT_LT(madeUp, 1.03) << "Faster than real time";
}

//////////////////////////////////////////////////
// One step takes 300 ms. Only 100 ms of it are made up, so the run ends
// 200 ms late.
TEST(RealTimeCatchUp, GZ_UTILS_TEST_DISABLED_ON_WIN32(MakesUpAtMostTheLimit))
{
  const double rtf = RealTimeFactor("0.1",
      std::make_shared<Stall>(0, 300ms, 500), 2000);
  EXPECT_NEAR(2.0 / 2.2, rtf, 0.03);
}

//////////////////////////////////////////////////
// A value that isn't a finite, non-negative number of seconds, all of it,
// is refused: late steps lose their time, as without the policy.
TEST(RealTimeCatchUp, GZ_UTILS_TEST_DISABLED_ON_WIN32(IgnoresBadValues))
{
  for (const std::string bad : {"soon", "nan", "inf", "-0.1", "0.1abc", ""})
  {
    const double rtf =
        RealTimeFactor(bad.empty() ? " " : bad,
                       std::make_shared<Stall>(10, 4ms), 1000);
    EXPECT_LT(rtf, 0.9) << "<real_time_catch_up>" << bad
                        << "</real_time_catch_up>";
  }
}

//////////////////////////////////////////////////
// A huge value is capped, not overflowed; spaces around a value are fine.
TEST(RealTimeCatchUp, GZ_UTILS_TEST_DISABLED_ON_WIN32(CapsHugeValues))
{
  for (const std::string value : {"1e300", " 0.1 "})
  {
    const double rtf =
        RealTimeFactor(value, std::make_shared<Stall>(10, 4ms), 1000);
    EXPECT_GT(rtf, 0.95) << "<real_time_catch_up>" << value
                         << "</real_time_catch_up>";
    EXPECT_LT(rtf, 1.03) << "Faster than real time with " << value;
  }
}
