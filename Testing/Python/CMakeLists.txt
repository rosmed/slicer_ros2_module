cmake_minimum_required(VERSION 3.5)

set(MODULE_NAME ROS2Tests)

slicerMacroBuildScriptedModule(
  NAME ${MODULE_NAME}
  SCRIPTS ${MODULE_NAME}.py
)

#-----------------------------------------------------------------------------
# Tests
#
# Tests run serially because they all use the same ROS 2 domain and some of
# them use the same node and topic names.

# Make sure the tests have access to the loadable modules: with multi-config
# generators (e.g. Visual Studio), they are built in a configuration
# subdirectory, which is not in the module paths that the slicer_add_python_*
# macros pass to the application.
if(CMAKE_CONFIGURATION_TYPES)
  set(MODULE_BUILD_DIR "")
  foreach(config ${CMAKE_CONFIGURATION_TYPES})
    list(APPEND MODULE_BUILD_DIR "${CMAKE_BINARY_DIR}/${Slicer_QTLOADABLEMODULES_LIB_DIR}/${config}")
  endforeach()
else()
  set(MODULE_BUILD_DIR "${CMAKE_BINARY_DIR}/${Slicer_QTLOADABLEMODULES_LIB_DIR}")
endif()
set(_slicer_args
  --additional-module-paths
    ${MODULE_BUILD_DIR}
    ${CMAKE_BINARY_DIR}/${Slicer_QTSCRIPTEDMODULES_LIB_DIR}
  )

# Tests that only need the ROS 2 libraries that this module is built with.
# Tests in ROS2Tests that require the ros2 command-line tool (turtlesim,
# parameters, services) are skipped if it is not available.
slicer_add_python_unittest(SCRIPT ${MODULE_NAME}.py
  SLICER_ARGS ${_slicer_args}
  RUN_SERIAL
  )
foreach(_test IN ITEMS
    test_virtual_camera
    test_examples
    test_robot_gui
    )
  slicer_add_python_test(SCRIPT Unit/${_test}.py
    SLICER_ARGS --no-main-window ${_slicer_args}
    RUN_SERIAL
    )
endforeach()

# Tests that require a ROS 2 installation (e.g. a Python interpreter that can
# import rclpy at /usr/bin/python3). Disabled by default, as no ROS 2
# installation is available on the Slicer extension build machines.
option(SlicerROS2_ENABLE_TESTS_REQUIRING_ROS_INSTALL
  "Enable tests that require a ROS 2 installation (not just the ROS 2 libraries this module is built with)"
  OFF
  )
if(SlicerROS2_ENABLE_TESTS_REQUIRING_ROS_INSTALL)
  slicer_add_python_test(SCRIPT Unit/test_robot_visuals.py
    SLICER_ARGS --no-main-window ${_slicer_args}
    RUN_SERIAL
    )
endif()
