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

#ifndef GZ_SIM_GUI_VISUALIZEFRUSTUM_HH_
#define GZ_SIM_GUI_VISUALIZEFRUSTUM_HH_

#include <memory>
#include <string>

#include "gz/sim/gui/GuiSystem.hh"
#include "gz/gui/qt.h"

namespace gz
{
namespace sim
{
// Inline bracket to help doxygen filtering.
inline namespace GZ_SIM_VERSION_NAMESPACE
{
  class VisualizeFrustumPrivate;

  class
#if defined(GZ_SIM_FRUSTUM_TESTS) && defined(__GNUC__)
    __attribute__((visibility("default")))
#endif
    VisualizeFrustum : public gz::sim::GuiSystem
  {
    Q_OBJECT

    Q_PROPERTY(QStringList cameras READ Cameras NOTIFY camerasChanged)
    Q_PROPERTY(QString selection READ Selection NOTIFY camerasChanged)

    public: VisualizeFrustum();
    public: ~VisualizeFrustum() override;
    public: void LoadConfig(const tinyxml2::XMLElement *) override;
    public: bool eventFilter(QObject *, QEvent *) override;
    public: void Update(const UpdateInfo &, EntityComponentManager &) override;
    public: QStringList Cameras() const;
    public: QString Selection() const;
    public: Q_INVOKABLE void Select(const QString &_name);
    public: Q_INVOKABLE void DisplayVisual(bool _value);
    public: Q_INVOKABLE void OnRefresh();
    signals: void camerasChanged();

    private: void LoadFrustum();
    private: std::unique_ptr<VisualizeFrustumPrivate> dataPtr;
  };
}
}
}
#endif
