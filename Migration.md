# Note on deprecations
A tick-tock release cycle allows easy migration to new software versions.
Obsolete code is marked as deprecated for one major release.
Deprecated code produces compile-time warnings. These warning serve as
notification to users that their code should be upgraded. The next major
release will remove the deprecated code.

## Gazebo Sim 10.x to 11.0

* **Header includes**
  * To reduce compile times, several public headers no longer include
    headers they don't use. Code that relied on these indirect includes
    must now include what it uses, typically `gz/msgs/Utility.hh` (for
    `msgs::Set` and `msgs::Convert`), `gz/sim/Conversions.hh` (for
    `sim::convert`), `gz/common/Console.hh`, `gz/common/Mesh.hh`,
    `gz/sim/components/Environment.hh`, specific `sdf/*.hh` headers or
    specific `gz/msgs/*.pb.h` headers.
    * The `StringSerializer` and `VectorSerializer` component serializers
      moved to the new `gz/sim/components/BasicSerializers.hh`, and
      `MsgSerializer` and `VectorDoubleSerializer` moved to the new
      `gz/sim/components/MsgSerializers.hh`. `gz/sim/components/Serialization.hh`
      still includes both. Components that use only these serializers (for
      example `Name.hh` and the joint state components) now include the new
      headers instead of `Serialization.hh`, so they no longer bring in
      `gz/sim/Conversions.hh`, `gz/msgs/Utility.hh` or `sdf/Sensor.hh`.
    * `gz/sim/Util.hh` forward declares `common::Mesh`, `sdf::Mesh` and
      `components::EnvironmentalData` instead of including their headers.
    * `gz/sim/comms/Broker.hh` no longer includes `sdf/sdf.hh`, and
      `gz/sim/comms/MsgManager.hh` no longer includes `gz/sim/System.hh`.

* **Removals**
  * **Hydrodynamics**: The `<water_density>` SDF parameter has been removed.
    It was loaded but never used in any computation because the stability
    derivatives (e.g. `<xUabsU>`, `<yVabsV>`) already incorporate fluid
    density. Existing SDF files that specify `<water_density>` will continue
    to load without error; the parameter is simply ignored.
  * **Hydrodynamics**: The system no longer implements `ISystemPostUpdate`.
    Its only job there was to find the current table loaded by
    `EnvironmentPreload`, which it did only while the world entity was new.
    The table is now read in `PreUpdate` whenever the world carries
    environmental data, so a model spawned after the first iteration and a
    data set reloaded at run time (through the `/world/<world>/environment`
    topic or the Environment Loader GUI) now reach the plugin; both were
    silently ignored before.
  * **Hydrodynamics**: A current loaded from environmental data
    (`<lookup_current_x|y|z>`) no longer silences the current topic and
    `<default_current>`; the two are added. A world that set both relied
    on the topic being ignored and now sees their sum.

* **Hydrodynamics**
  * The Coriolis terms of the plugin's added mass (`<xDotU>` and the other
    added mass parameters) had the wrong sign and now follow Fossen's
    equation. A body with more added mass in sway than in surge is now
    turned broadside to its motion (the Munk moment), as it is with the
    physics engine's `<fluid_added_mass>`; it used to be turned nose on.
    Models that set these parameters and were tuned around the old
    behavior may need retuning, or `<disable_coriolis>true</disable_coriolis>`
    to switch the term off. The LRAUV example worlds now set that flag, as
    the LRAUV project's own model does: with its coefficients the Munk
    moment makes the vehicle directionally unstable.
  * A link's `<fluid_added_mass>` is now found even when no other system
    has created the link's world pose component. The Coriolis correction
    in an ocean current and the error for added mass given both in the
    link and in the plugin now always apply to such a link.
  * The plugin no longer applies its own Coriolis force, from its added
    mass parameters, to a link with `<fluid_added_mass>`: the physics
    engine already applies it.

* **Buoyancy**
  * The buoyant force now acts at the collision geometry's centroid instead
    of the collision origin. This changes behavior for cone collisions
    (centroid a quarter length from the base) and mesh collisions (centroid
    wherever the geometry puts it); the origin centered primitives are
    unaffected. In graded mode the layer above the last declared interface
    uses the shape centroid as well.
  * Mesh collisions now honor the SDF `<scale>` element in buoyancy
    calculations: the displaced volume scales by the product of the three
    components and the centroid componentwise. Models that relied on the
    unscaled volume will float differently; the shipped example duck
    displaces an eighth of what it did.
  * The graded buoyancy mode now accounts for the orientation of each
    collision when slicing it against a fluid interface. Previously the
    slicing plane was always axis aligned in the shape's own frame, so a
    rolled or pitched shape displaced the wrong volume at the wrong
    centroid, and a heeled floating body could receive a capsizing moment
    instead of a righting moment. Bodies at nonzero roll or pitch near a
    fluid interface now float and right themselves per hydrostatic theory;
    models tuned to compensate for the old behavior may need retuning.

* **Entity wrapper classes (`Model`, `Link`, `World`)**
  * These now store their private data via `gz::utils::ImplPtr` (matching
    `Joint`, `Sensor`, `Light`, and `Actor`) instead of a hand-written
    `std::unique_ptr` pimpl. This is an **ABI break** — the size and layout of
    these classes changed — but the public API is unchanged: they remain
    copyable and movable with the same value semantics.
  * The `Model` and `World` destructors are **no longer `virtual`**. These are
    lightweight value handles around an entity id and were never intended to be
    used as polymorphic base classes (none of the sibling wrapper classes had a
    virtual destructor). Deriving from `Model` or `World` and deleting through a
    base pointer is no longer supported.

* **Deprecations**
  * **System topic configuration:**: The `<sub_topic>` SDF parameter in
    `AckermannSteering`, `JointController`, and `JointPositionController`
    originally prefixes the specified value with `/model/{model_name}/`.

    With the new model namespace support, `<sub_topic>` uses the model namespace
    as the prefix when one is specified, while preserving the original behavior
    otherwise.

    The `<sub_topic>` parameter is now deprecated. Users are encouraged to use
    `<topic>` together with the model namespace instead. Relative topics are
    prefixed with the model namespace when specified, while absolute topics
    (starting with `/`) remain unchanged.

    For example, the following configuration:

    ```xml
    <model name="robot1">
      <plugin ...>
        <sub_topic>cmd_vel</sub_topic>
      </plugin>
    </model>
    ```

    Can be replaced with:

    ```xml
    <model name="robot1" namespace="model/{name}">
      <plugin ...>
        <topic>cmd_vel</topic>
      </plugin>
    </model>
    ```

  Both configurations resolve to `/model/robot1/cmd_vel`.

  * **Hydrodynamics**: Added mass via plugin parameters (`<xDotU>`,
    `<yDotV>`, `<zDotW>`, `<kDotP>`, `<mDotQ>`, `<nDotR>`, and all
    cross terms `<*Dot*>`) is deprecated **when using the DART physics
    engine**. The explicit integration used by this path is conditionally
    stable. These parameters remain required for other physics engines
    (Bullet, MuJoCo) that do not support native added mass.

    When using the DART physics engine, use the SDF `<fluid_added_mass>`
    tag on the link's `<inertial>` element instead. The physics engine
    integrates added mass implicitly (unconditionally stable) and
    computes the full non-diagonal Coriolis matrix automatically.

    Other physics engines (Bullet, MuJoCo) do not support native added
    mass, so plugin-based parameters remain the only option for those
    backends.

    **Warning**: Do not set added mass in both `<fluid_added_mass>` and
    the plugin simultaneously. If both are active, forces are
    double-counted. The plugin now emits an error if this is detected.

    **Migration example (DART)** — replace:
    ```xml
    <plugin filename="gz-sim-hydrodynamics-system"
            name="gz::sim::systems::Hydrodynamics">
      <link_name>base_link</link_name>
      <xDotU>-4.876161</xDotU>
      <yDotV>-126.324739</yDotV>
      <zDotW>-126.324739</zDotW>
      <mDotQ>-33.46</mDotQ>
      <nDotR>-33.46</nDotR>
      <xUabsU>-6.2282</xUabsU>
      ...
    </plugin>
    ```

    with:
    ```xml
    <link name="base_link">
      <inertial>
        <fluid_added_mass>
          <xx>4.876161</xx>
          <yy>126.324739</yy>
          <zz>126.324739</zz>
          <qq>33.46</qq>
          <rr>33.46</rr>
        </fluid_added_mass>
      </inertial>
    </link>

    <plugin filename="gz-sim-hydrodynamics-system"
            name="gz::sim::systems::Hydrodynamics">
      <link_name>base_link</link_name>
      <disable_added_mass>true</disable_added_mass>
      <xUabsU>-6.2282</xUabsU>
      ...
    </plugin>
    ```

    Note that `<fluid_added_mass>` uses positive values (physical
    convention), while the legacy `<xDotU>` parameters use negative
    values (Fossen sign convention). See
    http://sdformat.org/spec?ver=1.11&elem=link#inertial_fluid_added_mass

    When both `<fluid_added_mass>` and an ocean current are active, the
    plugin automatically corrects the Coriolis force to use the velocity
    relative to the fluid rather than the absolute velocity.

  * **SpacecraftThrusterModel**: The `<sub_topic>` SDF parameter originally
    appends the specified value to `<topic>`, or to the model name if `<topic>`
    is not specified.

    With the new model namespace support, `<sub_topic>` is appended to the
    resolved topic name, which includes the model namespace when one is
    specified, while preserving the original behavior otherwise.

    The `<sub_topic>` parameter is now deprecated. Users are encouraged to
    use `<topic>` together with the model namespace instead. Relative topics
    are prefixed with the model namespace when specified, while absolute
    topics (starting with `/`) remain unchanged.

    For example, the following configuration:

    ```xml
    <model name="robot1">
      <plugin ...>
        <topic>motor</topic>
        <sub_topic>cmd</sub_topic>
      </plugin>
    </model>
    ```

    Can be replaced with:

    ```xml
    <model name="robot1" namespace="motor">
      <plugin ...>
        <topic>cmd</topic>
      </plugin>
    </model>
    ```

    Both configurations resolve to `/motor/cmd`.

  * `entityTypeStr` has been deprecated in favor of `entityTypeStrView`
    which has the same behavior but returns a `std::string_view` and avoids
    a memory allocation to improve performance.
  * Several `EntityComponentManager` APIs have been deprecated as part of the
    move to the Entt library:
    * `EachNoCache`, there is no explicit cache anymore, use `Each` instead.
    * `Entities`, Entities are not stored in a graph anymore, use
      `EntitiesVector` if you need all the entities in the world, combine it
      reading the `ParentEntity` and `Children` components if you need hierarchy
      information.
    * `ForEach` is an internal function that is not used anymore.
    * `ComponentTypesWithPeriodicChanges` is significantly more expensive in
      the new architecture and had no users so it has been deprecated.

  * **VelocityControl**: The `<link_name>` SDF parameter originally creates a
    command topic `/model/{model_name}/link/{link_name}/cmd_vel` for each
    specified link.

    With the new model namespace support, the default link command topic uses
    the model namespace as the prefix when one is specified, while preserving
    the original behavior otherwise.

    The `<link_name>` parameter is now deprecated. Users are encouraged to use
    `<link>` instead, which also supports an optional `<topic>` element for
    customizing the link command topic. Relative topics are prefixed with the
    model namespace when specified, while absolute topics (starting with `/`)
    remain unchanged.

    For example, the following configuration:

    ```xml
    <model name="robot1">
      <plugin ...>
        <link_name>base_link</link_name>
      </plugin>
    </model>
    ```

    Can be replaced with:

    ```xml
    <model name="robot1" namespace="/model/{name}">
      <plugin ...>
        <link>
          <name>base_link</name>
          <topic>link/base_link/cmd_vel<topic>
        </link>
      </plugin>
    </model>
    ```
    Both configurations resolve to `/model/robot1/link/base_link/cmd_vel`.

* **Breaking Changes**
  * `gz/sim/gui/GuiSystem.hh` now includes `<QObject>` instead of the
    `<QtCore>` umbrella header, and gz-gui 11 public headers no longer
    include `gz/gui/qt.h`. GUI plugins that relied on these headers to pull
    in Qt indirectly must include the Qt headers they use, such as
    `#include <QQuickItem>` or `#include <QQmlContext>`.
  * Plugins for entities spawned into the world should now be able to
    correctly find the world entity as its root entity during
    `System::Configure`. This is a behavior change as it impacts functions
    such as `scopedName` (from Utils class) which is widely used in the code
    base for generating a fully scoped name by traversing up the tree of
    parent entities. The `scopedName` function should now correctly include
    the world entity in the scope when it is called during `System::Configure`.
    One example breakage: The pose topic generated by the Pose Publisher system
    for models spawned into the world is affected, resulting in a change from
    `/<model_name>/pose` to `/model/<model>/pose`. The new topic name is
    is consistent with the topic names for models that already exist in the
    world, i.e. models that are not spawned.
  * Pose Publisher: `<publish_model_pose>` no longer takes the value of
    `<publish_nested_model_pose>` when it is not set. It now defaults to
    false, like the other `publish_*` options. A system that only sets
    `<publish_nested_model_pose>true</publish_nested_model_pose>` no longer
    publishes the pose of its top-level model. To keep the old behavior,
    also set `<publish_model_pose>true</publish_model_pose>`.
  * Component's `typeId` is now `constexpr`. It is not allowed to change it
    at runtime anymore. Furthermore component registration is now only allowed
    through the `GZ_SIM_REGISTER_COMPONENT` macro and components must be
    registered before they are instantiated, else a static assertion failure
    will be triggered at compile time.
  * The implementation of the EntityComponentManager now uses the entt library
    behind the scenes. This results in a few breaking changes:
    * The order of entities returned by the Each APIs is not guaranteed to be
      sorted anymore. Internal systems have been migrated to work regardless
      of entity order, downstream systems should be updated.
    * Entities are not stored in a `gz::math::Graph` anymore. Users that need
      hierarchy information should read the `ParentEntity` or `Children`
      components attached to entities.
    * Deleting a non existing entity now does not mark it for removal.
    * `HasComponentType` now returns whether the EntityComponentManager has any
      instance of the component, instead of whether it was ever created.
    * Removing components now can deallocate the memory, instead of just marking
      the component as removed and keeping it in place. Users are advised not to
      store any component pointer.
    * Queries with a repeated component are not allowed anymore. Users should
      make sure their `Each` calls don't have duplicated components of the same
      type.

## Gazebo Sim 9.x to 10.0

* Upgraded GUI framework from Qt5 to Qt6. All GUI plugins distributed by gz-sim
have been migrated. This upgrade affects all users' custom Gazebo GUI plugins.
Please see the
[Qt6 Migration tutorial](https://github.com/gazebosim/gz-gui/blob/main/tutorials/09_migration_qt6.md)
for information on how to port your Qt5 based plugins to Qt6.

### Removals

- **config.hh**:
   + The macro `GZ_SIM_GUI_CONFIG_PATH` has been removed.
     Please use `gz::sim::getGUIConfigPath()` instead.

   + The macro `GZ_SIM_SYSTEM_CONFIG_PATH` has been removed.
     Please use `gz::sim::getSystemConfigPath()` instead.

   + The macro `GZ_SIM_SERVER_CONFIG_PATH` has been removed.
     Please use `gz::sim::getServerConfigPath()` instead.

   + The macro `GZ_SIM_PLUGIN_INSTALL_DIR` has been removed.
     Please use `gz::sim::getPluginInstallDir()` instead.

   + The macro `GZ_SIM_GUI_PLUGIN_INSTALL_DIR` has been removed.
     Please use `gz::sim::getGUIPluginInstallDir()` instead.

   + The macro `GZ_SIM_WORLD_INSTALL_DIR` has been removed.
     Please use `gz::sim::getWorldInstallDir()` instead.

  **components/Factory.hh**:
    + `gz::sim::components::Factory::Register(const std::string &_type, ComponentDescriptorBase *_compDesc)` and
      `gz::sim::components::Factory::Register(const std::string &_type, ComponentDescriptorBase *_compDesc, RegistrationObjectId _regObjId)`
       have been removed. Instead, please use
       `gz::sim::components::Factory::Register(const char *_type, ComponentDescriptorBase *_compDesc, RegistrationObjectId  _regObjId)`
    + `gz::sim::components::Factory::Unregister()` has been removed. Instead, please use
       `gz::sim::components::Factory::Unregister(RegistrationObjectId  _regObjId)`.

## Gazebo Sim 8.x to 9.0

 * **Modified**:
   + In the Physics system, all `*VelocityCmd` components are now deleted after
     each time step, whereas previously the component values were set to `0`
     after each time step. Persistent velocity commands should be reapplied at
     each time step.
   + Default priority values are specified for the `Physics` and `UserCommands`
     systems to ensure that `Physics::Update` and `UserCommands::PreUpdate`
     execute before systems with default execution priority. Several constants
     for system priority are defined in `gz/sim/System.hh`.
   + The ForceTorque system has been changed from updating sensor data during
     the parallelized `PostUpdate` phase to use the sequential `Update` phase
     and writing directly to the ECM if a sensor entity has a `WrenchMeasured`
     component. The ForceTorque system priority is specified to use the
     `gz::sim::systems::kPostPhysicsSensorPriority` constant to ensure that its
     `Update` phase executes after `Physics::Update` and before systems with
     default priority.

## Gazebo Sim 7.x to 8.0
* **Deprecated**
    + `gz::sim::components::Factory::Register(const std::string &_type, ComponentDescriptorBase *_compDesc)` and
      `gz::sim::components::Factory::Register(const std::string &_type, ComponentDescriptorBase *_compDesc, RegistrationObjectId _regObjId)`
       have been deprecated. Instead, please use
       `gz::sim::components::Factory::Register(const char *_type, ComponentDescriptorBase *_compDesc, RegistrationObjectId  _regObjId)`
    + `gz::sim::components::Factory::Unregister()` has been deprecated. Instead, please use
       `gz::sim::components::Factory::Unregister(RegistrationObjectId  _regObjId)`.
* The type of the static data member `gz::sim::components::Component::typeName` has been changed from `std::string` to `const char*`.

## Gazebo Sim 6.x to 7.0

* **Deprecated**
  + The `ParticleEmitter2` system was renamed to `ParticleEmitter`. The
  `ParticleEmitter2` system is now deprecated. Please use the
  `ParticleEmitter` system.
* The `ignition::gazebo` namespace is deprecated and will be removed in future versions.
  Use `gz::sim` instead.
* Header files under `ignition/...` are deprecated and will be removed in future versions.
  Use `gz/...` instead.
* Configuration and log files are stored under `$HOME/.gz/sim` instead of
  `$HOME/.ignition/gazebo`
* The following `IGN_GAZEBO_` prefixed environment variables are deprecated and will be removed in future versions.
  Use the `GZ_SIM_` prefixed versions instead!
  * `IGN_GAZEBO_RENDER_ENGINE_PATH` -> `GZ_SIM_RENDER_ENGINE_PATH`
  * `IGN_GAZEBO_PHYSICS_ENGINE_PATH` -> `GZ_SIM_PHYSICS_ENGINE_PATH`
  * `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` -> `GZ_SIM_SYSTEM_PLUGIN_PATH`
  * `IGN_DEBUG_COMPONENT_FACTORY` -> `GZ_DEBUG_COMPONENT_FACTORY`
  * `IGN_GAZEBO_RESOURCE_PATH` -> `GZ_SIM_RESOURCE_PATH`
  * `IGN_GAZEBO_SERVER_CONFIG_PATH` -> `GZ_SIM_SERVER_CONFIG_PATH`
* The following `IGN_GAZEBO_` prefixed macros variables are deprecated and will be removed in future versions.
  Use the `GZ_SIM_` prefixed versions instead!
  * `IGN_GAZEBO_REGISTER_COMPONENT`
  * `IGN_GAZEBO_PLUGIN_INSTALL_DIR`
  * `IGN_GAZEBO_GUI_PLUGIN_INSTALL_DIR`
  * `IGN_GAZEBO_WORLD_INSTALL_DIR`
* The `gazebo` command line verb is deprecated.
  Use `sim` instead (e.g. `ign gazebo` -> `gz sim`).

* The shared libraries have `gz` where there used to be `ignition`.
  * Using the un-migrated version is still possible due to tick-tocks, but will be removed in future versions.

* The WorldStatistics message published on the 'stats' topic now has
a `stepping` field that should be used in place the 'step' field in the
message's header.

* **Breaking Changes**
  * The project name has been changed to use the `gz-` prefix, you **must** use the `gz` prefix!
    * This also means that any generated code that use the project name (e.g. CMake variables, in-source macros) would have to be migrated.
    * Some non-exhaustive examples of this include:
      * `GZ_<PROJECT>_<VISIBLE/HIDDEN>`
      * CMake `-config` files
      * Paths that depend on the project name

  * The `Scene3D` plugin has been removed and replaced with `gz-gui`'s `MinimalScene` plugin. See
    this same document for the instructions to replace it when it was deprecated 5.x to 6.x.
   Setting `<legacy>false</legacy>` is no longer required for `TransformControl` and
    `ViewAndle` plugins.

* Python library imports such `import ignition.gazebo` and `from ignition import
  gazebo` should be replaced with `import gz.sim7` and `from gz import sim7`.
  Note the change from `ignition` to `gz` and the addition of the major version
  number as a suffix to the package name.
## Ignition Gazebo 6.11.X to 6.12.X

 * **Modified**:
   + In the Hydrodynamics plugin, inverted the added mass contribution to make it
     act in the correct direction.

## Gazebo Sim 6.11.X to 6.12.X

 * **Modified**:
   + In the Hydrodynamics plugin, inverted the added mass contribution to make it
     act in the correct direction.

## Gazebo Sim 6.1 to 6.2

* If no `<namespace>` is given to the `Thruster` plugin, the namespace now
  defaults to the model name, instead of an empty string.

## Gazebo Sim 5.x to 6.x

* The ParticleEmitter system is deprecated. Please use the ParticleEmitter2
system.

* Marker example has been moved to Gazebo GUI.

* Some GUI plugins have been moved to Gazebo GUI. Gazebo Sim users don't need to
  change their configuration files, the plugins will be loaded the same way.
    * Grid Config
    * Tape Measure

* `dynamic_pose/info` topic is removed from `LogRecord` and `LogPlayback`
since pose information is being logged in the `changed_state` topic.

* The internal management of entities and components in the
  `EntityComponentManager` has been updated to improve runtime performance. As a
  result, several methods have been deprecated, and a few types have changed.
  * **Deprecated**:
    + All `EntityComponentManager` methods that use `ComponentKey` as an input
      parameter.
    + The `EntityComponentManager::First` method.
    + The `ComponentId` and `ComponentKey` types are now deprecated. A
      combination of `Entity` and `ComponentTypeId` should be used instead.
    + The `components::StorageDescriptorBase` and
      `components::StorageDescriptor<ComponentTypeT>` classes.
    + Methods in `components::Factory` that have deprecated input parameter
      types and/or deprecated return types.
        - The version of `components::Factory::Register` which has a
          `StorageDescriptorBase *` input parameter.
        - `components::Factory::NewStorage`
    + The `ComponentStorageBase` and `ComponentStorage<ComponentTypeT>` classes.
  * **Modified**:
    + `EntityComponentManager::CreateComponent` now returns a pointer to the
      created component instead of a `ComponentKey`.
    + `ComponentKey` has been modified to be a
      `std::pair<ComponentTypeId, Entity>` (it used to be a
      `std::pair<ComponentTypeId, ComponentId>`) since the `ComponentId` type
      is now deprecated. `ComponentKey` has also been deprecated, so usage of
      this type is discouraged (see the **Deprecated** section above for more
      information about how to replace usage of `ComponentKey`).

* The `GzScene3D` GUI plugin is being deprecated in favor of `MinimalScene`. In
  order to get the same functionality as `GzScene3D`, users need to add the
  following plugins:
    + `MinimalScene`: base rendering functionality
    + `GzSceneManager`: adds / removes / moves entities in the scene
    + `EntityContextMenuPlugin`: right-click menu
    + `InteractiveViewControl`: orbit controls
    + `CameraTracking`: Move to, follow, set camera pose
    + `MarkerManager`: Enables the use of markers
    + `SelectEntities`: Select entities clicking on the scene
    + `Spawn`: Functionality to spawn entities into the scene via GUI
    + `VisualizationCapabilities`: View collisions, inertial, CoM, joints, etc.

  SDF code for all these can be found in:
  https://github.com/gazebosim/gz-sim/blob/ff1c82b41e548dfdc8076374f9500db2df2c35a1/examples/worlds/minimal_scene.sdf#L29-L128

  Moreover, legacy mode needs to be turned off for the following plugins
  for them to work with `MinimalScene` (set `<legacy>false</legacy>`):
    + `TransformControl`: Translate and rotate
    + `ViewAndle`: Move camera to preset angles

* The `gui.config` and `server.config` files are now located in a versioned
  folder inside `$HOME/.gz/sim`, i.e. `$HOME/.gz/sim/6/gui.config`.

* The `Component::Clone` method has been marked `const` to reflect that it
  should not mutate internal component state. Component implementations that
  overrode the `Clone` method must also be marked `const`.

## Gazebo Sim 5.2 to 5.3

* If no `<namespace>` is given to the `Thruster` plugin, the namespace now
  defaults to the model name, instead of an empty string.

## Gazebo Sim 4.x to 5.x

* Use `cli` component of `gz-utils1`.

* `gz::sim::RenderUtil::SelectedEntities()` now returns a
  `const std::vector<Entity> &` instead of forcing a copy. The calling code
  should create a copy if it needs to modify the vector in some way.

* Default generated topic name for thermal cameras now includes the `/image`
  suffix. The `camera_info` topic has also been fixed to include the sensor
  name in the generated topic string. The naming scheme should be consistent
  with a normal camera sensor. Topic changes:
    * `/<prefix>/<sensor_name>` -> `/<prefix>/<sensor_name>/image`
    * `/<prefix>/camera_info` -> `/<prefix>/<sensor_name>/camera_info`

* Various `GuiEvent`s were deprecated in favor of their Gazebo GUI
  equivalents.
  * **Deprecated** `gz::sim::gui::SnapIntervals`
  * **Replacement** `gz::gui::SnapIntervals`
  * **Deprecated** `gz::sim::gui::Render`
  * **Replacement** `gz::gui::Render`
  * **Deprecated** `gz::sim::gui::SpawnPreviewModel`
  * **Replacement** `gz::gui::SpawnFromDescription`
  * **Deprecated** `gz::sim::gui::SnapPreviewPath`
  * **Replacement** `gz::gui::SnapFromPath`

* The `<direction>` tag of spot lights was previously not parsed by the
  scene, so all spot lights shone in the direction corresponding to the
  default `0 0 -1`. Since 5.x, the `<direction>` tag is correctly
  processed.

## Gazebo Sim 4.0.0 to 4.X.X

* Gazebo Sim 4.0.0 enabled double sided material by default but this
caused shadow artifacts to appear on some meshes. Double sided material is
now disabled and made an opt-in feature. Users can configure this property
in SDF by setting the `<visual><material><double_sided>` SDF element.

## Gazebo Sim 3.x to 4.x

* The `RenderUtil::SetEnabledSensors` callback in gazebo rendering has a new
  required function argument for the Entity of the sensor.
    * ***Removed***
      `public: void SetEnableSensors(bool, std::function<
          std::string(const sdf::Sensor &, const std::string &)>)`
    * ***Replacement***
      `public: void SetEnableSensors(bool, std::function<
          std::string(const sim::Entity &,
          const sdf::Sensor &, const std::string &)>)`

* Log playback using `<path>` SDF parameter is removed. Use --playback command
  line argument instead.

* `rendering::SceneManager`
    * **Deprecated**: `Entity EntityFromNode(const rendering::NodePtr &_node) const;`
    * **Replacement**: `Entity entity = std::get<int>(visual->UserData("gazebo-entity"));`

## Gazebo Sim 3.12.0 to 3.X.X

* Some sensors will only have the `SensorTopic` component after the 1st iteration.

## Gazebo Sim 2.x to 3.x

* Use gz-rendering3, gz-sensors3 and gz-gui3.

## Gazebo Sim 1.x to 2.x

* Changed component data types:
    * `Altimeter` now uses `sdf::Sensor`
    * `JointVelocity` now uses `std::vector<double>`

* Deprecated components:
    * `JointVelocity2`: use `JointVelocity`'s vector instead.

* The `--distributed` command line argument has been deprecated. Use
  `--network-role` instead.

* The `-f`/`--file` command line argument has been deprecated. The SDF
  file can now be loaded without a flag.

* The `gz-sim` command line tool is deprecated. The new tool is
  `gz sim`, which has all the same options, except for
  `--distributed` and `--file`/`-f`, which have been removed.

* The `entity_name` field in the messages published by the imu system is
updated to report its scoped name.

* Log files generated from Gazebo Sim 1.X are no longer compatible with
Gazebo Sim 2+ for playback. [BitBucket pull request
#257](https://osrf-migration.github.io/ignition-gh-pages/#!/ignitionrobotics/ign-gazebo/pull-requests/257)
added an SDF message to the start of log files.

* Log playback using `<path>` SDF parameter is deprecated. Use `--playback`
  command line argument instead.

## Gazebo Sim 1.0.2 to 1.1.0

* All headers in `gazebo/network` are no longer installed.

* The ignition-gazebo1-gui library has been changed to a `gui` component of
ignition-gazebo. To use the gui component downstream, update the find package
call in cmake to request for the component, e.g.
`gz_find_package(ignition-gazebo1 REQUIRED COMPONENTS gui)`, and link to the
`libgz-sim1::gui` target instead of `libgz-sim1-gui`
