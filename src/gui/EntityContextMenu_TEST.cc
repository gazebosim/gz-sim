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

#include <memory>

#include <gtest/gtest.h>

#include <QQmlComponent>
#include <QQmlEngine>
#include <QQuickItem>
#include <QQuickWindow>
#include <QTest>

#include <gz/gui/Application.hh>

#include "gz/sim/InstallationDirectories.hh"

#include "helpers/EnvTestFixture.hh"

namespace
{
/////////////////////////////////////////////////
QQuickItem *FindVisibleEntry(QQuickItem *_item, const QString &_label)
{
  if (!_item->isVisible())
    return nullptr;

  const auto text = _item->property("text").toString();
  // The older context menu put a chevron in the submenu labels.
  if (text == _label || text == _label + QStringLiteral(" >"))
    return _item;

  for (auto *child : _item->childItems())
  {
    if (auto *entry = FindVisibleEntry(child, _label))
      return entry;
  }
  return nullptr;
}
}  // namespace

class EntityContextMenuTest : public InternalFixture<::testing::Test>
{
};

/////////////////////////////////////////////////
TEST_F(EntityContextMenuTest, SwitchSubmenusOnHover)
{
  int argc = 1;
  char executable[] = "EntityContextMenu_TEST";
  char *argv[] = {executable, nullptr};
  gz::gui::Application app(argc, argv, gz::gui::WindowType::kDialog);
  app.Engine()->addImportPath(
      QString::fromStdString(gz::sim::getGUIPluginInstallDir()));

  QQmlComponent component(app.Engine());
  component.setData(R"(
    import QtQuick
    import QtQuick.Controls
    import GzSim 1.0 as GzSim

    ApplicationWindow {
      width: 800
      height: 600

      GzSim.EntityContextMenu { id: contextMenu }
      property Menu parentMenu
      readonly property Item popupOverlay: Overlay.overlay
      Component.onCompleted: parentMenu = contextMenu.data[0]

      function openContextMenu() {
        contextMenu.open("model", "model")
        parentMenu.x = 100
        parentMenu.y = 100
      }
    }
  )", QUrl());
  std::unique_ptr<QObject> window(component.create());
  ASSERT_NE(nullptr, window) << component.errorString().toStdString();
  auto *quickWindow = qobject_cast<QQuickWindow *>(window.get());
  ASSERT_NE(nullptr, quickWindow);
  quickWindow->show();
  ASSERT_TRUE(QTest::qWaitForWindowExposed(quickWindow));

  auto *parent = window->property("parentMenu").value<QObject *>();
  auto *overlay = qobject_cast<QQuickItem *>(
      window->property("popupOverlay").value<QObject *>());
  ASSERT_NE(nullptr, parent);
  ASSERT_NE(nullptr, overlay);

  const auto entryVisible = [&](const QString &_label)
  {
    return FindVisibleEntry(overlay, _label) != nullptr;
  };
  const auto hover = [&](const QString &_label)
  {
    auto *entry = FindVisibleEntry(overlay, _label);
    ASSERT_NE(nullptr, entry) << _label.toStdString();
    QTest::mouseMove(quickWindow,
        entry->mapToScene(entry->boundingRect().center()).toPoint());
  };
  const auto parentOpen = [&]
  {
    return parent->property("opened").toBool();
  };

  QTest::mouseMove(quickWindow, QPoint(20, 20));
  ASSERT_TRUE(QMetaObject::invokeMethod(window.get(), "openContextMenu"));
  ASSERT_TRUE(QTest::qWaitFor(parentOpen));

  const QString centerOfMass = QStringLiteral("Center of Mass");
  const QString follow = QStringLiteral("Follow");
  ASSERT_NO_FATAL_FAILURE(hover(QStringLiteral("View")));
  ASSERT_TRUE(QTest::qWaitFor([&] { return entryVisible(centerOfMass); }));
  ASSERT_TRUE(parentOpen()) << "The parent menu closed when View opened";

  ASSERT_NO_FATAL_FAILURE(hover(QStringLiteral("Follow Options")));
  ASSERT_TRUE(QTest::qWaitFor([&] { return entryVisible(follow); }));
  EXPECT_TRUE(QTest::qWaitFor([&] { return !entryVisible(centerOfMass); }));
  ASSERT_TRUE(parentOpen()) << "The parent menu closed when Follow opened";

  ASSERT_NO_FATAL_FAILURE(hover(QStringLiteral("Move To")));
  EXPECT_TRUE(QTest::qWaitFor([&] { return !entryVisible(follow); }));
  EXPECT_TRUE(parentOpen());
}
