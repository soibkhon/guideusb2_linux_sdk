# Locate libplug417serial.so + headers.
#
# Sets:
#   Plug417Serial_FOUND
#   Plug417Serial_LIBRARY
#   Plug417Serial_INCLUDE_DIR
# Imported target:
#   Plug417Serial::Plug417Serial
#
# Hints (in order):
#   PLUG417_SERIAL_ROOT (env or cache)
#   ~/Downloads/plug417serial (developer default)
#   /usr/local, /usr

set(_p417_hints
    $ENV{PLUG417_SERIAL_ROOT}
    ${PLUG417_SERIAL_ROOT}
    $ENV{HOME}/Downloads/plug417serial
    /usr/local
    /usr
)

find_path(Plug417Serial_INCLUDE_DIR
    NAMES plug417serial.h
    HINTS ${_p417_hints}
    PATH_SUFFIXES include
)

find_library(Plug417Serial_LIBRARY
    NAMES plug417serial
    HINTS ${_p417_hints}
    PATH_SUFFIXES lib lib64 .
)

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(Plug417Serial
    REQUIRED_VARS Plug417Serial_LIBRARY Plug417Serial_INCLUDE_DIR
)

if(Plug417Serial_FOUND AND NOT TARGET Plug417Serial::Plug417Serial)
    add_library(Plug417Serial::Plug417Serial UNKNOWN IMPORTED)
    set_target_properties(Plug417Serial::Plug417Serial PROPERTIES
        IMPORTED_LOCATION             "${Plug417Serial_LIBRARY}"
        INTERFACE_INCLUDE_DIRECTORIES "${Plug417Serial_INCLUDE_DIR}"
    )
endif()

mark_as_advanced(Plug417Serial_LIBRARY Plug417Serial_INCLUDE_DIR)
