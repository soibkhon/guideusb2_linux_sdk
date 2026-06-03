cmake_minimum_required(VERSION 3.16)
project(guideusb2
        VERSION 0.1.0
        DESCRIPTION "Linux SDK for Guide PLUG417-family UVC thermal cameras"
        LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

option(GUIDEUSB2_BUILD_EXAMPLES "Build C++ examples"      ON)
option(GUIDEUSB2_BUILD_PYTHON   "Build pybind11 bindings" OFF)
option(GUIDEUSB2_BUILD_GUI      "Stage the Qt GUI viewer (needs Python bindings)" OFF)
option(GUIDEUSB2_BUILD_ROS2     "Build ROS2 node"         OFF)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)
find_package(Threads REQUIRED)
find_package(Plug417Serial REQUIRED)

add_library(guideusb2 SHARED
    src/camera.cpp
    src/transport_uvc.cpp
    src/frame_parser.cpp
    src/serial.cpp
    src/palette.cpp
    src/temperature.cpp
    src/upgrade.cpp
    src/errors.cpp
)
add_library(guideusb2::guideusb2 ALIAS guideusb2)

target_include_directories(guideusb2
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(guideusb2
    PUBLIC
        Threads::Threads
    PRIVATE
        PkgConfig::LIBUSB
        Plug417Serial::Plug417Serial
        ${CMAKE_DL_LIBS}
)

target_compile_options(guideusb2 PRIVATE -Wall -Wextra -Wpedantic -Wno-unused-parameter)

set_target_properties(guideusb2 PROPERTIES
    SOVERSION ${PROJECT_VERSION_MAJOR}
    VERSION   ${PROJECT_VERSION}
)

if(GUIDEUSB2_BUILD_EXAMPLES)
    add_subdirectory(examples)
endif()

if(GUIDEUSB2_BUILD_PYTHON)
    find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
    find_package(pybind11 CONFIG REQUIRED)
    add_subdirectory(python)
endif()

if(GUIDEUSB2_BUILD_GUI)
    if(NOT GUIDEUSB2_BUILD_PYTHON)
        message(FATAL_ERROR "GUIDEUSB2_BUILD_GUI requires GUIDEUSB2_BUILD_PYTHON=ON")
    endif()
    add_subdirectory(gui)
endif()

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

set(GUIDEUSB2_CMAKE_INSTALL_DIR ${CMAKE_INSTALL_LIBDIR}/cmake/guideusb2)

install(TARGETS guideusb2
        EXPORT  guideusb2Targets
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(DIRECTORY include/guideusb2
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

# Export targets so downstream projects can `find_package(guideusb2)`.
install(EXPORT guideusb2Targets
        FILE        guideusb2Targets.cmake
        NAMESPACE   guideusb2::
        DESTINATION ${GUIDEUSB2_CMAKE_INSTALL_DIR})

# Ship FindPlug417Serial.cmake alongside the package config so downstream
# `find_package(guideusb2)` calls can transitively resolve the dependency.
install(FILES cmake/FindPlug417Serial.cmake
        DESTINATION ${GUIDEUSB2_CMAKE_INSTALL_DIR})

configure_package_config_file(
    cmake/guideusb2Config.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/guideusb2Config.cmake
    INSTALL_DESTINATION ${GUIDEUSB2_CMAKE_INSTALL_DIR}
)

write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/guideusb2ConfigVersion.cmake
    VERSION       ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)

install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/guideusb2Config.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/guideusb2ConfigVersion.cmake
    DESTINATION ${GUIDEUSB2_CMAKE_INSTALL_DIR})

# Install the udev rule so the camera is usable without sudo and the
# kernel uvcvideo driver gets out of the way. udev reload happens
# automatically via the install-time message below.
install(FILES packaging/99-guide-usb2.rules
        DESTINATION /etc/udev/rules.d
        COMPONENT   udev)

install(CODE "
    if(NOT \"\$ENV{DESTDIR}\" STREQUAL \"\")
        message(STATUS \"DESTDIR set; skipping udevadm reload (run on the target instead)\")
    else()
        message(STATUS \"Reloading udev rules...\")
        execute_process(COMMAND udevadm control --reload RESULT_VARIABLE _r1)
        execute_process(COMMAND udevadm trigger          RESULT_VARIABLE _r2)
        if(NOT _r1 EQUAL 0 OR NOT _r2 EQUAL 0)
            message(WARNING \"udevadm reload/trigger failed (non-root install?). Run manually: sudo udevadm control --reload && sudo udevadm trigger\")
        endif()
    endif()
")

message(STATUS "guideusb2 ${PROJECT_VERSION}")
message(STATUS "  libusb-1.0:      ${LIBUSB_VERSION}")
message(STATUS "  plug417serial:   ${Plug417Serial_LIBRARY}")
message(STATUS "  examples:        ${GUIDEUSB2_BUILD_EXAMPLES}")
message(STATUS "  python:          ${GUIDEUSB2_BUILD_PYTHON}")
message(STATUS "  gui:             ${GUIDEUSB2_BUILD_GUI}")
message(STATUS "  ros2:            ${GUIDEUSB2_BUILD_ROS2} (separate workspace)")
