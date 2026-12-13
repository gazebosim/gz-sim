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
#include <gz/msgs/double.pb.h>
#include <gz/msgs/stringmsg.pb.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <set>
#include <string>
#include <thread>

#include <gz/common/Console.hh>
#include <gz/common/Util.hh>
#include <gz/sim/TestFixture.hh>
#include <gz/transport/Node.hh>

#include "test/test_config.hh"

/////////////////////////////////////////////////
TEST(RfidReaderTest, DetectAndDynamicRange) {
  gz::common::Console::SetVerbosity(4);

  const auto worldPath = gz::common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test", "worlds", "rfid_reader.sdf");

  gz::sim::TestFixture fixture(worldPath);

  std::mutex mtx;
  std::set<std::string> detectedTags;

  gz::transport::Node node;
  node.Subscribe("/rfid/detections",
      std::function<void(const gz::msgs::StringMsg &)>(
          [&](const gz::msgs::StringMsg &_msg) {
            std::lock_guard<std::mutex> lock(mtx);
            detectedTags.insert(_msg.data());
          }));

  fixture.Finalize();

  // Run 100 steps (1.0s sim time at 0.01s step): only "alpha" is within 2.0m
  fixture.Server()->Run(true, 100, false);

  {
    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(1u, detectedTags.count("alpha"));
    EXPECT_EQ(0u, detectedTags.count("beta"));
  }

  // Negative range update should be ignored
  auto rangePub = node.Advertise<gz::msgs::Double>("/rfid/set_range");
  gz::msgs::Double invalidRange;
  invalidRange.set_data(-5.0);
  rangePub.Publish(invalidRange);

  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  fixture.Server()->Run(true, 50, false);

  {
    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(1u, detectedTags.count("alpha"));
    EXPECT_EQ(0u, detectedTags.count("beta"));
  }

  // Dynamically expand range to 6.0m via Gazebo Transport
  gz::msgs::Double validRange;
  validRange.set_data(6.0);
  rangePub.Publish(validRange);

  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  fixture.Server()->Run(true, 100, false);

  {
    std::lock_guard<std::mutex> lock(mtx);
    EXPECT_EQ(1u, detectedTags.count("alpha"));
    EXPECT_EQ(1u, detectedTags.count("beta"));
  }
}

/////////////////////////////////////////////////
TEST(RfidReaderTest, ResetResumesScanning) {
  const auto worldPath = gz::common::joinPaths(
      std::string(PROJECT_SOURCE_PATH), "test", "worlds", "rfid_reader.sdf");

  gz::sim::TestFixture fixture(worldPath);

  std::atomic<int> msgCount{0};
  gz::transport::Node node;
  node.Subscribe("/rfid/detections",
      std::function<void(const gz::msgs::StringMsg &)>(
          [&](const gz::msgs::StringMsg &) {
            msgCount.fetch_add(1);
          }));

  fixture.Finalize();
  fixture.Server()->Run(true, 50, false);
  EXPECT_GT(msgCount.load(), 0);

  fixture.Server()->ResetAll();
  msgCount.store(0);

  fixture.Server()->Run(true, 50, false);
  EXPECT_GT(msgCount.load(), 0);
}
