add_executable(hello_stream hello_stream.cpp)
target_link_libraries(hello_stream PRIVATE guideusb2)

add_executable(probe_status probe_status.cpp)
target_link_libraries(probe_status PRIVATE guideusb2)

add_executable(sync_probe sync_probe.cpp)
target_link_libraries(sync_probe PRIVATE PkgConfig::LIBUSB)

add_executable(integration_test integration_test.cpp)
target_link_libraries(integration_test PRIVATE guideusb2)

# Install the user-facing example binaries (diagnostic tools sync_probe
# and integration_test stay build-tree-only).
install(TARGETS hello_stream probe_status
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
