gz_add_gui_plugin(VisualizeFrustum
  SOURCES VisualizeFrustum.cc CameraState.cc
  QT_HEADERS VisualizeFrustum.hh
  TEST_SOURCES CameraState_TEST.cc CameraPanel_TEST.cc
  PRIVATE_LINK_LIBS
    gz-rendering::core
)

# Only the plugin and its test consumers need the test entry points.
if(TARGET UNIT_CameraState_TEST OR TARGET UNIT_CameraPanel_TEST)
  target_compile_definitions(VisualizeFrustum PUBLIC GZ_SIM_FRUSTUM_TESTS)
endif()
