# Stage the GUI into the build tree next to the Python bindings so the
# launcher can find them via a relative path.

set(GUI_OUT "${CMAKE_BINARY_DIR}/gui")
file(MAKE_DIRECTORY "${GUI_OUT}")

configure_file(viewer.py             "${GUI_OUT}/viewer.py"             COPYONLY)
configure_file(guideusb2-viewer      "${GUI_OUT}/guideusb2-viewer"      COPYONLY)

# Ensure the launcher is executable in the build tree.
file(CHMOD "${GUI_OUT}/guideusb2-viewer"
     PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
                 GROUP_READ GROUP_EXECUTE
                 WORLD_READ WORLD_EXECUTE)

install(PROGRAMS guideusb2-viewer DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES    viewer.py
        DESTINATION ${CMAKE_INSTALL_DATADIR}/guideusb2)

message(STATUS "  gui launcher:    ${GUI_OUT}/guideusb2-viewer")
