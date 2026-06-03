pybind11_add_module(_guideusb2 MODULE
    bindings.cpp
)

target_link_libraries(_guideusb2 PRIVATE guideusb2::guideusb2)
target_compile_options(_guideusb2 PRIVATE -Wall -Wextra -Wno-unused-parameter)

set_target_properties(_guideusb2 PROPERTIES
    OUTPUT_NAME "_guideusb2"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python/guideusb2"
)

# Drop a thin __init__.py next to the .so so `import guideusb2` works from
# the build dir (PYTHONPATH=build/python). For installs we'll use a proper
# setup.py later; this is enough for development.
file(WRITE "${CMAKE_BINARY_DIR}/python/guideusb2/__init__.py"
"from ._guideusb2 import *  # re-export the C++ module surface\n"
"from ._guideusb2 import __version__\n"
)
