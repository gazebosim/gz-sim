set(TEST_TYPE "INTEGRATION")

set(tests
  ackermann_steering_system.cc
  actor.cc
  acoustic_comms.cc
  advanced_lift_drag_system.cc
  air_pressure_system.cc
  air_speed_system.cc
  altimeter_system.cc
  added_mass.cc
  apply_joint_force_system.cc
  apply_link_wrench_system.cc
  battery_plugin.cc
  breadcrumbs.cc
  buoyancy.cc
  buoyancy_engine.cc
  collada_world_exporter.cc
  components.cc
  contact_system.cc
  cpu_lidar_system.cc
  detachable_joint.cc
  diff_drive_system.cc
  drive_to_pose_controller_system.cc
  dynamic_detachable_joint.cc
  each_new_removed.cc
  entity_erase.cc
  entity_system.cc
  entity_semantics_system.cc
  environment_preload_system.cc
  environmental_sensor_system.cc
  events.cc
  examples_build.cc
  follow_actor_system.cc
  force_torque_system.cc
  fuel_cached_server.cc
  halt_motion.cc
  hydrodynamics.cc
  hydrodynamics_flags.cc
  imu_system.cc
  include_sim_hh.cc
  joint.cc
  joint_controller_system.cc
  joint_position_controller_system.cc
  joint_state_publisher_system.cc
  joint_trajectory_controller_system.cc
  kinematic_force_torque_system.cc
  kinematic_links.cc
  kinetic_energy_monitor_system.cc
  lift_drag_system.cc
  level_manager.cc
  level_manager_runtime_performers.cc
  legacy_default_plugins.cc
  light.cc
  lighter_than_air_dynamics.cc
  link.cc
  load_system_static_registry.cc
  logical_camera_system.cc
  logical_audio_sensor_plugin.cc
  lookup_wheel_slip_system.cc
  magnetometer_system.cc
  material.cc
  mecanum_drive_system.cc
  mesh_inertia_calculation.cc
  model.cc
  model_photo_shoot_default_joints.cc
  model_photo_shoot_random_joints.cc
  model_photo_shoot_reset.cc
  multicopter.cc
  multiple_servers.cc
  navsat_system.cc
  nested_model_physics.cc
  network_handshake.cc
  odometry_publisher.cc
  particle_emitter.cc
  perfect_comms.cc
  performer_detector.cc
  physics_system.cc
  play_pause.cc
  pose_publisher_system.cc
  projector.cc
  rf_comms.cc
  recreate_entities.cc
  reset.cc
  reset_detachable_joint.cc
  save_world.cc
  spacecraft.cc
  scene_broadcaster_system.cc
  sdf_frame_semantics.cc
  sdf_include.cc
  sensor.cc
  spherical_coordinates.cc
  swerve_drive_system.cc
  thruster.cc
  timeline_publisher.cc
  touch_plugin.cc
  tracked_vehicle_system.cc
  trajectory_follower_system.cc
  triggered_publisher.cc
  user_commands.cc
  velocity_control_system.cc
  log_system.cc
  wheel_slip.cc
  wind_effects.cc
  world.cc
  world_control_state.cc
)

if (libwebsockets_FOUND)
  list(APPEND tests websocket_server.cc)
endif()

# elevator system causes compile errors on windows
if (NOT WIN32)
  list(APPEND tests elevator_system.cc)
endif()

# Tests that require a valid display
set(tests_needing_display
  actor_trajectory.cc
  camera_lens_flare.cc
  camera_sensor_background.cc
  camera_sensor_background_from_scene.cc
  camera_sensor_global_illumination.cc
  camera_video_record_system.cc
  depth_camera.cc
  distortion_camera.cc
  dvl_system.cc
  dvl_system_bottom_tracking.cc
  dvl_system_water_mass_tracking.cc
  gpu_lidar.cc
  markers.cc
  mesh_uri.cc
  optical_tactile_plugin.cc
  reset_sensors.cc
  rgbd_camera.cc
  scene_manager.cc
  sensors_system.cc
  sensors_system_battery.cc
  sensors_system_update_rate.cc
  shader_param_system.cc
  thermal_sensor_system.cc
  thermal_system.cc
  triggered_camera.cc
  wide_angle_camera.cc
)

# Disable tests that need CLI if gz-tools is not found
if (MSVC OR NOT GZ_TOOLS_PROGRAM)
  list(REMOVE_ITEM tests log_system.cc)
endif()

# Add systems that need a valid display here.
# \todo(anyone) Find a way to run these tests with a virtual display such Xvfb
# or Xdummy instead of skipping them
if(VALID_DISPLAY AND VALID_DRI_DISPLAY)
  list(APPEND tests ${tests_needing_display})
else()
  message(STATUS
    "Skipping these INTEGRATION tests because a valid display was not found:")
  foreach(test ${tests_needing_display})
    message(STATUS " ${test}")
  endforeach(test)
endif()

# Add tests that need pybind11
if (${pybind11_FOUND})
  list(APPEND tests python_system_loader.cc)
endif()

if (MSVC)
  # Warning #4251 is the "dll-interface" warning that tells you when types used
  # by a class are not being exported. These generated source files have private
  # members that don't get exported, so they trigger this warning. However, the
  # warning is not important since those members do not need to be interfaced
  # with.
  set_source_files_properties(${tests} COMPILE_FLAGS "/wd4251 /wd4146")
endif()

link_directories(${PROJECT_BINARY_DIR}/test)
include_directories(${PROJECT_SOURCE_DIR}/test)

gz_build_tests(TYPE INTEGRATION
  SOURCES
    ${tests}
  LIB_DEPS
    ${EXTRA_TEST_LIB_DEPS}
    ${PROJECT_LIBRARY_TARGET_NAME}-rendering
  ENVIRONMENT
    GZ_SIM_INSTALL_PREFIX=${CMAKE_INSTALL_PREFIX}
    GZ_IP=127.0.0.1
)


# For INTEGRATION_physics_system, we need to check what version of DART is
# available so that we can disable tests that are unsupported by the particular
# version of physics engine
cmake_policy(PUSH)
if (POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()
gz_find_package(DART CONFIG)
cmake_policy(POP)
if (DART_FOUND AND TARGET INTEGRATION_physics_system)
  # Only adding include directories, no need to link against DART to check version
  target_include_directories(INTEGRATION_physics_system SYSTEM PRIVATE ${DART_INCLUDE_DIRS})
  target_compile_definitions(INTEGRATION_physics_system PRIVATE HAVE_DART)

  target_link_libraries(INTEGRATION_physics_system
    gz-math::eigen3
  )
endif()

if (TARGET INTEGRATION_tracked_vehicle_system)
  target_link_libraries(INTEGRATION_tracked_vehicle_system
    gz-physics::core
    gz-plugin::loader
  )
endif()

if (TARGET INTEGRATION_model_photo_shoot_default_joints)
  target_link_libraries(INTEGRATION_model_photo_shoot_default_joints
    gz-rendering::gz-rendering
  )
endif()

if (TARGET INTEGRATION_model_photo_shoot_random_joints)
  target_link_libraries(INTEGRATION_model_photo_shoot_random_joints
    gz-rendering::gz-rendering
  )
endif()

if (TARGET INTEGRATION_model_photo_shoot_reset)
  target_link_libraries(INTEGRATION_model_photo_shoot_reset
    gz-rendering::gz-rendering
  )
endif()

if (TARGET INTEGRATION_log_system)
  target_link_libraries(INTEGRATION_log_system
    gz-transport::log
  )
endif()

# The websocket_server security regression tests exercise WebsocketServer's
# private OnAsset() and the nested Connection type via a friend declaration.
# gz-cmake builds the production shared library with visibility=hidden, so
# linking against libgz-sim-websocket-server-system.so does not expose
# those symbols. We instead recompile WebsocketServer.cc directly into the
# test executable and add the same third-party libraries the plugin links
# against so that private symbols are accessible.
if (TARGET INTEGRATION_websocket_server)
  target_sources(INTEGRATION_websocket_server PRIVATE
    ${PROJECT_SOURCE_DIR}/src/systems/websocket_server/WebsocketServer.cc
  )
  target_include_directories(INTEGRATION_websocket_server PRIVATE
    ${PROJECT_SOURCE_DIR}/src/systems/websocket_server
  )
  target_compile_definitions(INTEGRATION_websocket_server PRIVATE
    BUILD_TESTING
  )
  target_link_libraries(INTEGRATION_websocket_server
    websockets_shared
    gz-common::gz-common
    gz-common::graphics
    gz-fuel_tools::gz-fuel_tools
    gz-msgs::core
    gz-plugin::core
    gz-transport::core
  )
endif()

if (TARGET INTEGRATION_collada_world_exporter)
  target_link_libraries(INTEGRATION_collada_world_exporter
    gz-common::graphics
  )
endif()

if(TARGET INTEGRATION_reset_sensors)
  target_link_libraries(INTEGRATION_reset_sensors
    gz-common::graphics
  )
endif()

# The default timeout (240s) doesn't seem to be enough for this test.
if(TARGET INTEGRATION_tracked_vehicle_system )
  set_tests_properties(INTEGRATION_tracked_vehicle_system PROPERTIES TIMEOUT 300)
endif()

if(TARGET INTEGRATION_examples_build)
  set_tests_properties(INTEGRATION_examples_build PROPERTIES TIMEOUT 320)
endif()

if(VALID_DISPLAY AND VALID_DRI_DISPLAY AND TARGET INTEGRATION_sensors_system)
  target_link_libraries(INTEGRATION_sensors_system
    gz-rendering::gz-rendering
  )
  target_link_libraries(INTEGRATION_actor_trajectory
    gz-rendering::gz-rendering
  )
endif()

if (TARGET INTEGRATION_python_system_loader)
  set_property(TEST INTEGRATION_python_system_loader APPEND PROPERTY
    ENVIRONMENT_MODIFICATION
    "PYTHONPATH=path_list_prepend:${CMAKE_INSTALL_PREFIX}/${CMAKE_INSTALL_LIBDIR}/python")
endif()

if (TARGET INTEGRATION_load_system_static_registry)
  # The linker option -force_load (for Clang) or --whole-archive (for GNU)
  # or /WHOLEARCHIVE: (for MSVC) needs to be specified to ensure that the
  # global structs specified in the static plugin module get loaded even
  # without any explicit reference to the loaded symbols
  # (only the interfaces are referenced).
  if (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    target_link_libraries(INTEGRATION_load_system_static_registry
      -WHOLEARCHIVE:$<TARGET_FILE:TestStaticModelSystem>)

    # The whole-archive invocation doesn't correctly compute dependencies,
    # so explicitly require the plugin before the test can build.
    add_dependencies(INTEGRATION_load_system_static_registry
      TestStaticModelSystem)
  else()
    target_link_libraries(INTEGRATION_load_system_static_registry
      gz-plugin::loader
      $<$<CXX_COMPILER_ID:GNU>:-Wl,--whole-archive>
      $<$<CXX_COMPILER_ID:Clang>:-force_load>
      $<$<CXX_COMPILER_ID:AppleClang>:-force_load> TestStaticModelSystem
      $<$<CXX_COMPILER_ID:GNU>:-Wl,--no-whole-archive>)
  endif()
endif()

# Physics engines each test file is known to pass with, declared in the file
# with GZ_SIM_TEST_PHYSICS_ENGINES, see test/helpers/PhysicsEngines.hh. Files
# without it only run with the default engine, which must match the default of
# the Physics system.
set(default_physics_engine dartsim)

# Engines that GZ_SIM_TEST_PHYSICS_ENGINES accepts, one per gz-physics engine
# plugin. Declaring any other name is an error, to catch typos.
set(known_physics_engines dartsim tpe bullet bullet-featherstone mujoco)

# Settings of the plain test that the runs with other engines keep
set(copied_test_properties ENVIRONMENT ENVIRONMENT_MODIFICATION TIMEOUT)

# Run each test with the physics engines it declares, reusing the same
# executable. The default engine uses the plain test, which is disabled when the
# file doesn't declare that engine.
foreach(test_source ${tests})
  get_filename_component(test_name ${test_source} NAME_WE)
  set(base_test INTEGRATION_${test_name})
  set(test_path ${CMAKE_CURRENT_SOURCE_DIR}/${test_source})
  if (NOT TEST ${base_test} OR NOT EXISTS ${test_path})
    continue()
  endif()

  # Configure again when the file changes, so that edits to the declaration
  # take effect on the next build
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${test_path})

  file(STRINGS ${test_path} declaration
    REGEX "^[ \t]*GZ_SIM_TEST_PHYSICS_ENGINES\\(.*\\)")
  if (NOT declaration)
    continue()
  endif()
  list(GET declaration 0 declaration)
  string(REGEX REPLACE "^[ \t]*GZ_SIM_TEST_PHYSICS_ENGINES\\((.*)\\).*" "\\1"
    engines "${declaration}")
  string(REGEX REPLACE "[\" \t]" "" engines "${engines}")
  string(REPLACE "," ";" ${test_name}_physics_engines "${engines}")
  foreach(engine ${${test_name}_physics_engines})
    if (NOT engine IN_LIST known_physics_engines)
      list(JOIN known_physics_engines ", " known_engines)
      message(FATAL_ERROR "${test_source} declares the unknown physics engine "
        "[${engine}]. Known engines: ${known_engines}")
    endif()
  endforeach()

  if (NOT default_physics_engine IN_LIST ${test_name}_physics_engines)
    set_tests_properties(${base_test} PROPERTIES DISABLED TRUE)
    if (TEST check_${base_test})
      set_tests_properties(check_${base_test} PROPERTIES DISABLED TRUE)
    endif()
  endif()

  # Read the settings before any engine is set on the plain test
  foreach(property ${copied_test_properties})
    get_test_property(${base_test} ${property} base_${property})
  endforeach()

  foreach(engine ${${test_name}_physics_engines})
    # Look for each engine plugin only once
    if (NOT DEFINED ${engine}_plugin_found)
      find_package(gz-physics QUIET COMPONENTS ${engine}-plugin)
      if (TARGET gz-physics::${engine}-plugin)
        set(${engine}_plugin_found TRUE)
      else()
        set(${engine}_plugin_found FALSE)
        message(STATUS "Skipping INTEGRATION tests with the [${engine}] "
          "physics engine because its plugin was not found")
      endif()
    endif()
    if (NOT ${engine}_plugin_found)
      continue()
    endif()

    if (engine STREQUAL default_physics_engine)
      set(engine_test ${base_test})
    else()
      set(engine_test ${base_test}_${engine})
      add_test(NAME ${engine_test} COMMAND ${base_test}
        --gtest_output=xml:${CMAKE_BINARY_DIR}/test_results/${engine_test}.xml)

      foreach(property ${copied_test_properties})
        if (base_${property})
          set_property(TEST ${engine_test} PROPERTY ${property}
            "${base_${property}}")
        endif()
      endforeach()

      if (Python3_Interpreter_FOUND)
        add_test(check_${engine_test} ${Python3_EXECUTABLE}
          ${GZ_CMAKE_TOOLS_DIR}/check_test_ran.py
          ${CMAKE_BINARY_DIR}/test_results/${engine_test}.xml)
      endif()
    endif()

    set_property(TEST ${engine_test} APPEND PROPERTY
      ENVIRONMENT "_GZ_SIM_TEST_PHYSICS_ENGINE=gz-physics-${engine}-plugin")
    set_property(TEST ${engine_test} APPEND PROPERTY LABELS ${engine})
  endforeach()
endforeach()
