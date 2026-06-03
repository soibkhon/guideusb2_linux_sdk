cmake_minimum_required(VERSION 3.16)
project(guideusb2_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Locate libguideusb2 next to this workspace. Two strategies:
#   1) installed via cmake install (preferred long-term)
#   2) dev-tree path: ~/Downloads/guideusb2_linux_sdk
if(NOT TARGET guideusb2::guideusb2)
  find_package(guideusb2 QUIET)
endif()

if(NOT TARGET guideusb2::guideusb2)
  set(_g2_dev "$ENV{HOME}/Downloads/guideusb2_linux_sdk")
  message(STATUS "guideusb2 not installed — falling back to dev tree at ${_g2_dev}")
  add_library(guideusb2_imported SHARED IMPORTED)
  set_target_properties(guideusb2_imported PROPERTIES
    IMPORTED_LOCATION "${_g2_dev}/build/libguideusb2.so"
    INTERFACE_INCLUDE_DIRECTORIES "${_g2_dev}/include")
  add_library(guideusb2::guideusb2 ALIAS guideusb2_imported)
endif()

add_executable(guideusb2_node src/guideusb2_node.cpp)
ament_target_dependencies(guideusb2_node
  rclcpp sensor_msgs std_msgs)
target_link_libraries(guideusb2_node guideusb2::guideusb2)

install(TARGETS guideusb2_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

ament_package()
