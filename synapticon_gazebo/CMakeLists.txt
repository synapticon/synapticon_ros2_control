# SPDX-License-Identifier: MIT
# Copyright (c) 2026 Synapticon GmbH
# Copyright (c) 2026 b-robotized GmbH

cmake_minimum_required(VERSION 3.8)
project(synapticon_gazebo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

# The environment variable lets rosdep and colcon discover the optional dependencies.
# The CMake option alone only enables compilation when those dependencies are already available.
if("$ENV{SYNAPTICON_HAL_GAZEBO}" STREQUAL "ON")
  set(_hal_default ON)
else()
  set(_hal_default OFF)
endif()
option(SYNAPTICON_HAL_GAZEBO "Build the Gazebo HAL" ${_hal_default})

if(NOT SYNAPTICON_HAL_GAZEBO)
  message(STATUS "${PROJECT_NAME}: built only with SYNAPTICON_HAL_GAZEBO=ON, nothing to build")
  ament_package()
  return()
endif()

if(NOT "$ENV{SYNAPTICON_HAL_GAZEBO}" STREQUAL "ON")
  message(WARNING "Export SYNAPTICON_HAL_GAZEBO=ON before rosdep and colcon to include the Gazebo HAL dependencies.")
endif()

find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(synapticon_hardware REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/gazebo_cia402_hal.cpp
  src/gz_joint_link.cpp
  src/velocity_drive.cpp
)
target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(${PROJECT_NAME}
  PUBLIC pluginlib::pluginlib rclcpp::rclcpp synapticon_hardware::synapticon_hardware
  PRIVATE gz-msgs::core gz-transport::core)
# gz-transport keeps threads running for the life of the process, so the library must stay loaded when the hardware
# interface drops its HAL loader.
target_link_options(${PROJECT_NAME} PRIVATE -Wl,-z,nodelete)

# The HAL, loaded by SynapticonSystemInterface as `gazebo_cia402`.
pluginlib_export_plugin_description_file(synapticon_hardware gazebo_hal_plugin.xml)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

# The example robot with one drive, its controllers and its launch file.
install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # The simulated drive, and the HAL on a joint link that needs no Gazebo.
  foreach(test_name test_velocity_drive test_gazebo_cia402_hal)
    ament_add_gmock(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME})
    target_include_directories(${test_name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  endforeach()

  # The link to Gazebo, against a gz-transport node of the test. Its own partition keeps other Gazebo traffic out.
  ament_add_gmock(test_gz_joint_link test/test_gz_joint_link.cpp)
  target_link_libraries(test_gz_joint_link ${PROJECT_NAME} gz-msgs::core gz-transport::core)
  target_include_directories(test_gz_joint_link PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  set_property(TEST test_gz_joint_link APPEND PROPERTY ENVIRONMENT "GZ_PARTITION=synapticon_gazebo_link_test")

  # The example robot in a Gazebo server without a window, on its own Gazebo partition. Its ROS domain is above
  # those of the launch tests of synapticon_bringup, which count up from 80.
  add_launch_test(test/test_gazebo_1dof.py TARGET test_gazebo_1dof TIMEOUT 180)
  set_property(TEST test_gazebo_1dof APPEND PROPERTY ENVIRONMENT
    "ROS_DOMAIN_ID=100" "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST" "GZ_PARTITION=synapticon_gazebo_test")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(pluginlib rclcpp synapticon_hardware)
ament_package()
