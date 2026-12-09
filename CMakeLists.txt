macro (undefine_python)
  unset(PYTHON_EXECUTABLE CACHE)
  unset(Python3_EXECUTABLE CACHE)
  unset(PYTHON_EXECUTABLE)
  unset(Python3_EXECUTABLE)
endmacro ()

# Set CMake policy to handle empty list elements (fixes Python FindPython error)
if(POLICY CMP0007)
  cmake_policy(SET CMP0007 NEW)
endif()
if(POLICY CMP0074)
  cmake_policy(SET CMP0074 NEW)
endif()

# Detect when included as a subdirectory of a 3D Slicer SuperBuild extension
set(_default_build_slicer_extension OFF)
if(DEFINED EXTENSION_NAME AND NOT CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(_default_build_slicer_extension ON)
endif()
option(SlicerROS2_BUILD_SLICER_EXTENSION
  "Build as a module inside a 3D Slicer Extension (skip standalone Slicer/colcon setup)"
  ${_default_build_slicer_extension})

if(NOT SlicerROS2_BUILD_SLICER_EXTENSION)
  # Before Slicer does anything, let's find the default Python
  find_package (Python3 COMPONENTS Interpreter)
  if (Python3_Interpreter_FOUND)
    if (DEFINED ROS_Python3_EXECUTABLE)
      # Use existing cached ROS_Python3_EXECUTABLE
    else ()
      set (ROS_Python3_EXECUTABLE ${Python3_EXECUTABLE} CACHE INTERNAL "Python interpreter for ROS 2")
    endif ()
  endif ()

  # unset settings so we can go back and forth between Slicer vs ROS2 preferences
  undefine_python ()
  unset (CMAKE_INSTALL_PREFIX)

  # SlicerConfig.cmake does god knows what to the build tree but it
  # needs to be the first thing we do
  find_package(Slicer REQUIRED COMPONENTS ConfigurePrerequisites)
  cmake_minimum_required(VERSION 3.5)
  project(slicer_ros2_module)

  # Use mold linker if available
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    find_program(MOLD_EXECUTABLE NAMES mold)
    if(MOLD_EXECUTABLE)
      message(STATUS "Found mold: ${MOLD_EXECUTABLE}, using as linker.")
      add_link_options("-fuse-ld=mold")
    else()
      message(WARNING "mold linker not found. It is highly recommended to install mold for significantly faster linking (e.g., 'sudo apt install mold').")
    endif()
  endif()
else()
  if(NOT DEFINED ROS_Python3_EXECUTABLE)
    if(DEFINED Python3_EXECUTABLE AND EXISTS "${Python3_EXECUTABLE}")
      set(ROS_Python3_EXECUTABLE "${Python3_EXECUTABLE}" CACHE INTERNAL "Python interpreter for ROS 2")
    elseif(DEFINED PYTHON_EXECUTABLE AND EXISTS "${PYTHON_EXECUTABLE}")
      set(ROS_Python3_EXECUTABLE "${PYTHON_EXECUTABLE}" CACHE INTERNAL "Python interpreter for ROS 2")
    endif()
  endif()
endif()

set(MINIMAL_ROS_DIR "" CACHE PATH "Path to minimal ROS 2 install prefix")
set(ASSIMP_DIR "" CACHE PATH "Path to assimp install prefix (optional)")

# Linux uses native ROS 2 by default, even when its environment is not sourced.
# Other platforms prefer native ROS 2 when available. Explicit options and
# pre-built minimal ROS prefixes still take precedence.
set(_default_minimal_ros ON)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  set(_default_minimal_ros OFF)
elseif(NOT DEFINED SlicerROS2_USE_MINIMAL_ROS AND NOT MINIMAL_ROS_DIR)
  find_package(ament_cmake QUIET)
  if(ament_cmake_FOUND)
    set(_default_minimal_ros OFF)
  endif()
endif()
option(SlicerROS2_USE_MINIMAL_ROS "Build minimal_ros2 as an external project" ${_default_minimal_ros})

if(SlicerROS2_USE_MINIMAL_ROS AND NOT SlicerROS2_SUPERBUILD_BUILDING_INNER AND NOT MINIMAL_ROS_DIR)
  message(STATUS "SlicerROS2: building minimal ROS 2 via Superbuild")
  include(Superbuild.cmake)
  return()
endif()

# set list of required packages
set (
  SlicerROS2_ROS_DEPENDENCIES
  # core
  ament_cmake
  ament_index_cpp
  rclcpp
  rclcpp_action
  kdl_parser
  urdf
  tf2
  tf2_ros
  turtlesim
  # messages and services
  std_msgs
  std_srvs
  geometry_msgs
  sensor_msgs
  shape_msgs
  object_recognition_msgs
  trajectory_msgs
  moveit_msgs
  rosbag2_interfaces
  moveit_ros_planning
  moveit_core
  moveit_ros_planning_interface
  # KDL solver
  orocos_kdl
)

if (MINIMAL_ROS_DIR)
  if(WIN32)
    set(_path_sep ";")
  else()
    set(_path_sep ":")
  endif()
  if(DEFINED ENV{AMENT_PREFIX_PATH})
    set(ENV{AMENT_PREFIX_PATH} "${MINIMAL_ROS_DIR}${_path_sep}$ENV{AMENT_PREFIX_PATH}")
  else()
    set(ENV{AMENT_PREFIX_PATH} "${MINIMAL_ROS_DIR}")
  endif()
  file(GLOB _minimal_ros_python_dirs
    "${MINIMAL_ROS_DIR}/lib/python*/site-packages"
    "${MINIMAL_ROS_DIR}/Lib/site-packages"
    "${MINIMAL_ROS_VENV_DIR}/lib/python*/site-packages"
    "${MINIMAL_ROS_VENV_DIR}/Lib/site-packages"
    "${MINIMAL_ROS_SOURCE_DIR}/.venv/lib/python*/site-packages"
    "${MINIMAL_ROS_SOURCE_DIR}/.venv/Lib/site-packages"
    "${CMAKE_BINARY_DIR}/minimal_ros2-prefix/src/minimal_ros2/.venv/lib/python*/site-packages"
    "${CMAKE_BINARY_DIR}/minimal_ros2-prefix/src/minimal_ros2/.venv/Lib/site-packages"
    "${MINIMAL_ROS_DIR}/../minimal_ros2-prefix/src/minimal_ros2/.venv/lib/python*/site-packages"
    "${MINIMAL_ROS_DIR}/../minimal_ros2-prefix/src/minimal_ros2/.venv/Lib/site-packages"
    "${MINIMAL_ROS_DIR}/../.venv/lib/python*/site-packages"
    "${MINIMAL_ROS_DIR}/../.venv/Lib/site-packages"
  )
  foreach(_dir ${_minimal_ros_python_dirs})
    if(DEFINED ENV{PYTHONPATH})
      set(ENV{PYTHONPATH} "${_dir}${_path_sep}$ENV{PYTHONPATH}")
    else()
      set(ENV{PYTHONPATH} "${_dir}")
    endif()
  endforeach()
  file(GLOB _minimal_ros_opt_dirs "${MINIMAL_ROS_DIR}/opt/*")
  foreach(_opt_dir ${_minimal_ros_opt_dirs})
    if(IS_DIRECTORY "${_opt_dir}")
      list(INSERT CMAKE_PREFIX_PATH 0 "${_opt_dir}")
    endif()
  endforeach()
  list(INSERT CMAKE_PREFIX_PATH 0 "${MINIMAL_ROS_DIR}")
  list(REMOVE_ITEM SlicerROS2_ROS_DEPENDENCIES
    ament_cmake
  )
  list(APPEND SlicerROS2_ROS_DEPENDENCIES
    rcl_logging_spdlog
  )
  set(_default_turtlesim OFF)
  set(_default_moveit OFF)
  set(SlicerROS2_USE_AMENT OFF)
  message(STATUS "SlicerROS2: using minimal ROS 2 from ${MINIMAL_ROS_DIR}")
else()
  set(_default_turtlesim ON)
  set(_default_moveit ON)
  set(SlicerROS2_USE_AMENT ON)
  message(STATUS "SlicerROS2: using native ROS 2 (minimal ROS 2 build skipped)")
endif()

if (ASSIMP_DIR)
  list(INSERT CMAKE_PREFIX_PATH 0 "${ASSIMP_DIR}")
  set(assimp_ROOT "${ASSIMP_DIR}")
  if (EXISTS "${ASSIMP_DIR}/lib/cmake")
    file(GLOB _assimp_cmake_dirs "${ASSIMP_DIR}/lib/cmake/assimp*")
    if (_assimp_cmake_dirs)
      list(GET _assimp_cmake_dirs 0 _assimp_cmake_dir)
      set(assimp_DIR "${_assimp_cmake_dir}" CACHE PATH "Path to assimpConfig.cmake" FORCE)
    endif()
  endif()
endif()

option(SlicerROS2_ENABLE_TURTLESIM "Build TurtleSim demo support" ${_default_turtlesim})
option(SlicerROS2_LINK_MOVEIT "Link directly against MoveIt C++ libraries (moveit_core, moveit_ros_planning, moveit_ros_planning_interface); when OFF, MoveIt is accessed over ROS 2 services/actions" ${_default_moveit})

if (SlicerROS2_ENABLE_TURTLESIM)
  # Since Kilted, TurtleSim interfaces are provided separately from the node.
  set(SlicerROS2_TURTLESIM_INTERFACES turtlesim)
  find_package(turtlesim_msgs QUIET)
  if(turtlesim_msgs_FOUND)
    set(SlicerROS2_TURTLESIM_INTERFACES turtlesim_msgs)
    list(REMOVE_ITEM SlicerROS2_ROS_DEPENDENCIES turtlesim)
    list(APPEND SlicerROS2_ROS_DEPENDENCIES turtlesim_msgs)
  endif()
else()
  list(REMOVE_ITEM SlicerROS2_ROS_DEPENDENCIES
    turtlesim
  )
endif()

if (NOT SlicerROS2_LINK_MOVEIT)
  list(REMOVE_ITEM SlicerROS2_ROS_DEPENDENCIES
    moveit_ros_planning
    moveit_core
    moveit_ros_planning_interface
  )
endif()

configure_file(
  ${CMAKE_CURRENT_SOURCE_DIR}/vtkSlicerROS2Config.h.in
  ${CMAKE_CURRENT_BINARY_DIR}/vtkSlicerROS2Config.h
)
include_directories(
  ${CMAKE_CURRENT_BINARY_DIR}
)

if(APPLE AND EXISTS "/opt/homebrew")
  list(APPEND CMAKE_PREFIX_PATH "/opt/homebrew")
endif()

set (SlicerROS2_ROS_LIBRARIES "")

foreach (dep ${SlicerROS2_ROS_DEPENDENCIES})
  find_package(${dep} REQUIRED)
  include_directories (${${dep}_INCLUDE_DIRS})
  set (SlicerROS2_ROS_LIBRARIES ${SlicerROS2_ROS_LIBRARIES} ${${dep}_LIBRARIES})
endforeach ()

# Explicitly add kdl_parser libraries
if (kdl_parser_FOUND)
  set (SlicerROS2_ROS_LIBRARIES ${SlicerROS2_ROS_LIBRARIES} ${kdl_parser_LIBRARIES})
endif ()

#-----------------------------------------------------------------------------

set(MODULE_NAME ROS2)
set(MODULE_TITLE "Slicer ROS")

string(TOUPPER ${MODULE_NAME} MODULE_NAME_UPPER)

if(NOT SlicerROS2_BUILD_SLICER_EXTENSION)
  # Now, we really find Slicer package but we need to make sure we unset
  # PYTHON_EXECUTABLE (likely set by ROS 2) so Slicer doesn't complain
  # (note that most Ubuntu and ROS 2 python packages will not be usable in
  # Slicer)
  undefine_python ()

  # Unset CURL variables set by ROS2 packages that conflict with Slicer's bundled CURL
  unset(CURL_INCLUDE_DIR CACHE)
  unset(CURL_LIBRARY CACHE)
  unset(CURL_INCLUDE_DIR)
  unset(CURL_LIBRARY)

  find_package(Slicer REQUIRED)
  include(${Slicer_USE_FILE})

  # Define paths for third-party extensions relative to CMAKE_INSTALL_PREFIX.
  set(SlicerROS2_EXTENSIONS_INSTALL_DIR "extensions")
  set(SlicerROS2_EXTENSIONS_CONFIG_DIR "${SlicerROS2_EXTENSIONS_INSTALL_DIR}/config")

  # Slicer sets default output directories to its own build tree.
  # We override them here to keep all build artifacts within our colcon build folder.
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/bin)
  set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/lib)
  set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/lib)

  set(Slicer_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_RUNTIME_OUTPUT_DIRECTORY})
  set(Slicer_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_LIBRARY_OUTPUT_DIRECTORY})
  set(Slicer_QTLOADABLEMODULES_BIN_DIR "bin")
  set(Slicer_QTLOADABLEMODULES_LIB_DIR "lib")
  set(Slicer_QTSCRIPTEDMODULES_BIN_DIR "bin")
  set(Slicer_QTSCRIPTEDMODULES_LIB_DIR "lib")
  set(Slicer_VTK_WRAP_HIERARCHY_DIR ${CMAKE_CURRENT_BINARY_DIR})
endif()

# Set after including Slicer to avoid errors during CMake step.  This
# is for ROS Galactic, Foxy uses CXX 14...
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

#---------------------------------------------------------------------------

add_subdirectory(MRML)
add_subdirectory(Logic)
add_subdirectory(python)

#-----------------------------------------------------------------------------
set(MODULE_EXPORT_DIRECTIVE "Q_SLICER_QTMODULES_${MODULE_NAME_UPPER}_EXPORT")

# Current_{source,binary} and Slicer_{Libs,Base} already included
set(MODULE_INCLUDE_DIRECTORIES
  ${CMAKE_CURRENT_SOURCE_DIR}/Logic
  ${CMAKE_CURRENT_BINARY_DIR}/Logic
  ${CMAKE_CURRENT_SOURCE_DIR}/Widgets
  ${CMAKE_CURRENT_BINARY_DIR}/Widgets
  )

set(MODULE_SRCS
  qSlicer${MODULE_NAME}Module.cxx
  qSlicer${MODULE_NAME}Module.h
  qSlicer${MODULE_NAME}ModuleWidget.cxx
  qSlicer${MODULE_NAME}ModuleWidget.h
  )

set(MODULE_MOC_SRCS
  qSlicer${MODULE_NAME}Module.h
  qSlicer${MODULE_NAME}ModuleWidget.h
  )

set(MODULE_UI_SRCS
  Resources/UI/qSlicer${MODULE_NAME}ModuleWidget.ui
  Resources/UI/qSlicer${MODULE_NAME}RobotWidget.ui
  )

set(MODULE_TARGET_LIBRARIES
  vtkSlicer${MODULE_NAME}ModuleLogic
  ${kdl_parser_LIBRARIES}
  ${orocos_kdl_LIBRARIES}
  ${urdf_LIBRARIES}
  ${tf2_ros_LIBRARIES}
  ${tf2_LIBRARIES}
  ${rqt_gui_cpp_LIBRARIES}
  )
set(MODULE_RESOURCES
  Resources/qSlicer${MODULE_NAME}Module.qrc
  )

#-----------------------------------------------------------------------------
slicerMacroBuildLoadableModule(
  NAME ${MODULE_NAME}
  TITLE ${MODULE_TITLE}
  EXPORT_DIRECTIVE ${MODULE_EXPORT_DIRECTIVE}
  INCLUDE_DIRECTORIES ${MODULE_INCLUDE_DIRECTORIES}
  SRCS ${MODULE_SRCS}
  MOC_SRCS ${MODULE_MOC_SRCS}
  UI_SRCS ${MODULE_UI_SRCS}
  TARGET_LIBRARIES ${MODULE_TARGET_LIBRARIES}
  RESOURCES ${MODULE_RESOURCES}
  )

if(BUILD_TESTING)
  add_subdirectory(Testing)
endif()

add_subdirectory(ROS2MotionControl)

if(SlicerROS2_BUILD_SLICER_EXTENSION)
  install(DIRECTORY examples/
    DESTINATION ${Slicer_INSTALL_THIRDPARTY_SHARE_DIR}/examples
    COMPONENT RuntimeLibraries
    FILES_MATCHING PATTERN "*.py")
  return()
endif()

# Slicer uses its bundled Python for wrapping. Restore the ROS interpreter
# for ament's package processing, including the target used by newer ament.
set(Python3_EXECUTABLE ${ROS_Python3_EXECUTABLE} CACHE STRING "ROS Python" FORCE)
set(PYTHON_EXECUTABLE ${ROS_Python3_EXECUTABLE} CACHE STRING "ROS Python" FORCE)
if(TARGET Python3::Interpreter)
  set_property(TARGET Python3::Interpreter PROPERTY
    IMPORTED_LOCATION "${ROS_Python3_EXECUTABLE}")
endif()

# Slicer macro will change the project name to ROS2 and ament_package
# will report this as an error
project(slicer_ros2_module)

# Register environment hooks to set Slicer module paths
# We configure it first to perform CMake variable substitution
configure_file(
  slicer_ros2_module_env_hook.sh.in
  slicer_ros2_module_env_hook.sh
  @ONLY
)
if (SlicerROS2_USE_AMENT)
  ament_environment_hooks(
    "${CMAKE_CURRENT_BINARY_DIR}/slicer_ros2_module_env_hook.sh"
  )
endif()

# Pre-create the third-party extension install prefix so it exists before any extension is installed.
install(CODE "execute_process(COMMAND ${CMAKE_COMMAND} -E make_directory \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/${SlicerROS2_EXTENSIONS_CONFIG_DIR}\")")

add_subdirectory(launch)
add_subdirectory(scripts)


# Small startup stubs delegate to the importable package; no demo logic is copied.
install(DIRECTORY examples/
  DESTINATION share/${PROJECT_NAME}/examples
  COMPONENT slicer_ros2_examples
  FILES_MATCHING PATTERN "*.py")

if (SlicerROS2_USE_AMENT)
  ament_package()
endif()
