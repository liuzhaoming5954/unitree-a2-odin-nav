cmake_minimum_required(VERSION 3.16)
project(a2_cmd_vel_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(SIMULATION_MODE "Compile without linking physical unitree_sdk2" OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Pure control logic library: zero dependency on unitree_sdk2 or CycloneDDS.
add_library(a2_bridge_core STATIC
  src/a2_bridge.cpp
  src/sim_chassis_sdk.cpp
)
target_include_directories(a2_bridge_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(a2_bridge_core
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
)

add_executable(a2_cmd_vel_bridge
  src/a2_cmd_vel_bridge_main.cpp
  src/unitree_a2_sdk.cpp
)
target_link_libraries(a2_cmd_vel_bridge
  a2_bridge_core
  pthread
)

if(SIMULATION_MODE)
  message(STATUS "a2_cmd_vel_bridge: SIMULATION_MODE=ON (skipping unitree_sdk2 linkage)")
  target_compile_definitions(a2_cmd_vel_bridge PRIVATE A2_SIMULATION_MODE)
else()
  # Locate unitree_sdk2 from -DUNITREE_SDK2_ROOT, env UNITREE_SDK2_ROOT,
  # installed CMake package (/opt/unitree_robotics), or sibling source repo.
  set(_SDK_CANDIDATES "")
  if(DEFINED UNITREE_SDK2_ROOT AND NOT UNITREE_SDK2_ROOT STREQUAL "")
    list(APPEND _SDK_CANDIDATES "${UNITREE_SDK2_ROOT}")
  endif()
  if(DEFINED ENV{UNITREE_SDK2_ROOT} AND NOT "$ENV{UNITREE_SDK2_ROOT}" STREQUAL "")
    list(APPEND _SDK_CANDIDATES "$ENV{UNITREE_SDK2_ROOT}")
  endif()
  list(APPEND _SDK_CANDIDATES
    "/opt/unitree_robotics"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../../../unitree_sdk2"
  )

  set(_FOUND_UNITREE_SDK2 FALSE)
  find_package(unitree_sdk2 QUIET PATHS ${_SDK_CANDIDATES})
  if(TARGET unitree_sdk2)
    set(_FOUND_UNITREE_SDK2 TRUE)
    get_target_property(_SDK_INC unitree_sdk2 INTERFACE_INCLUDE_DIRECTORIES)
    if(TARGET ddsc)
      get_target_property(_DDS_LIB ddsc IMPORTED_LOCATION)
      get_filename_component(_DDS_LIB_DIR "${_DDS_LIB}" DIRECTORY)
    else()
      set(_DDS_LIB_DIR "/opt/unitree_robotics/lib")
    endif()
    message(STATUS "a2_cmd_vel_bridge: found unitree_sdk2 CMake package (ddsc dir: ${_DDS_LIB_DIR})")
    target_include_directories(a2_cmd_vel_bridge SYSTEM PRIVATE ${_SDK_INC})
    target_link_libraries(a2_cmd_vel_bridge unitree_sdk2)
    target_link_options(a2_cmd_vel_bridge PRIVATE "-Wl,-rpath,${_DDS_LIB_DIR}")
  else()
    foreach(_CAND IN LISTS _SDK_CANDIDATES)
      set(_HDR_DIR "${_CAND}/include")
      set(_SDK_LIB_FILE "${_CAND}/lib/${CMAKE_SYSTEM_PROCESSOR}/libunitree_sdk2.a")
      set(_DDS_DIR "${_CAND}/thirdparty/lib/${CMAKE_SYSTEM_PROCESSOR}")
      if(EXISTS "${_HDR_DIR}/unitree/robot/a2/sport/sport_client.hpp"
         AND EXISTS "${_SDK_LIB_FILE}"
         AND EXISTS "${_DDS_DIR}/libddsc.so")
        set(_FOUND_UNITREE_SDK2 TRUE)
        message(STATUS "a2_cmd_vel_bridge: using unitree_sdk2 source tree at ${_CAND}")
        target_include_directories(a2_cmd_vel_bridge SYSTEM PRIVATE
          "${_HDR_DIR}"
          "${_CAND}/thirdparty/include"
          "${_CAND}/thirdparty/include/ddscxx"
        )
        target_link_libraries(a2_cmd_vel_bridge
          "${_SDK_LIB_FILE}"
          "${_DDS_DIR}/libddscxx.so"
          "${_DDS_DIR}/libddsc.so"
        )
        target_link_options(a2_cmd_vel_bridge PRIVATE "-Wl,-rpath,${_DDS_DIR}")
        break()
      endif()
    endforeach()
  endif()

  if(NOT _FOUND_UNITREE_SDK2)
    message(FATAL_ERROR
      "unitree_sdk2 not found. Pass -DSIMULATION_MODE=ON for offline builds, "
      "or set -DUNITREE_SDK2_ROOT=<path>.")
  endif()
endif()

install(TARGETS a2_cmd_vel_bridge
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_a2_bridge test/test_a2_bridge.cpp TIMEOUT 120)
  target_include_directories(test_a2_bridge PRIVATE test)
  target_link_libraries(test_a2_bridge a2_bridge_core)

  ament_add_pytest_test(test_a2_control_launch test/test_a2_control_launch.py TIMEOUT 60)
endif()

ament_package()
