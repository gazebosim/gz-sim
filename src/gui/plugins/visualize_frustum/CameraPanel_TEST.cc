/*
 * Copyright (C) 2025 Open Source Robotics Foundation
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
#include <memory>
#include <gtest/gtest.h>
#include <QApplication>
#include <QQmlComponent>
#include <QQmlContext>
#include <QQmlEngine>
#include <QUrl>
#include <gz/msgs/serialized_map.pb.h>
#include <sdf/Root.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/EventManager.hh>
#include <gz/sim/SdfEntityCreator.hh>
#include <gz/sim/components/Name.hh>
#include "VisualizeFrustum.hh"

using namespace gz::sim;

// Exercise the real plugin QML and ECM producer, with no camera transport
// publishers and no rendering engine. Rendering is tested separately.
TEST(CameraPanelTest, SelectionWithoutTransportAndPendingRemoval)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  qputenv("QT_QUICK_BACKEND", "software");
  int argc = 1;
  char arg0[] = "CameraPanel_TEST";
  char *argv[] = {arg0, nullptr};
  QApplication app(argc, argv);
  EntityComponentManager server, gui;
  EventManager events;
  sdf::Root root;
  const auto errors = root.LoadSdfString(
      "<sdf version='1.10'><world name='w'><model name='m'>"
      "<static>true</static><link name='link'>"
      "<sensor name='a' type='camera'><topic>/same</topic>"
      "<camera><horizontal_fov>1</horizontal_fov>"
      "<image><width>640</width><height>480</height></image>"
      "<clip><near>0.1</near><far>10</far></clip></camera></sensor>"
      "<sensor name='b' type='camera'><topic>/same</topic>"
      "<gz_frame_id>external_optical_frame</gz_frame_id>"
      "<camera><horizontal_fov>1</horizontal_fov>"
      "<image><width>640</width><height>480</height></image>"
      "<clip><near>0.1</near><far>10</far></clip></camera></sensor>"
      "</link></model></world></sdf>");
  ASSERT_TRUE(errors.empty());
  ASSERT_NE(nullptr, root.WorldByIndex(0));
  SdfEntityCreator creator(server, events);
  ASSERT_NE(kNullEntity, creator.CreateEntities(root.WorldByIndex(0)));
  gz::msgs::SerializedStateMap initial;
  server.State(initial, {}, {}, true);
  gui.SetEntityCreateOffset(1000000);
  gui.SetState(initial);

  VisualizeFrustum plugin;
  QQmlEngine engine;
  QQmlContext context(engine.rootContext());
  context.setContextProperty("_VisualizeFrustum", &plugin);
  QQmlComponent ui(&engine,
      QUrl("qrc:/VisualizeFrustum/VisualizeFrustum.qml"));
  ASSERT_TRUE(ui.isReady()) << ui.errorString().toStdString();
  std::unique_ptr<QObject> panel(ui.create(&context));
  ASSERT_NE(nullptr, panel);
  auto *combo = panel->findChild<QObject *>("cameraSelector");
  ASSERT_NE(nullptr, combo);

  plugin.Update({}, gui);
  app.processEvents();
  const auto names = plugin.Cameras();
  ASSERT_EQ(2, names.size());
  EXPECT_EQ(QString("w::m::link::a"), names.at(0));
  EXPECT_EQ(QString("w::m::link::b"), names.at(1));
  EXPECT_EQ(names.at(0), combo->property("currentText").toString());
  ASSERT_TRUE(QMetaObject::invokeMethod(combo, "activated", Q_ARG(int, 1)));
  app.processEvents();
  EXPECT_EQ(names.at(1), plugin.Selection());
  EXPECT_EQ(names.at(1), combo->property("currentText").toString());

  gui.RequestRemoveEntity(gui.EntityByComponents(components::Name("b")));
  // Real GuiRunner updates each plugin before processing removals.
  plugin.Update({}, gui);
  app.processEvents();
  EXPECT_TRUE(plugin.Selection().isEmpty());
  EXPECT_EQ(-1, combo->property("currentIndex").toInt());
  EXPECT_EQ(1, plugin.Cameras().size());
}
