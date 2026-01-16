# FindMAVSDK.cmake - locate the MAVSDK C++ client library
#
# This module defines the following variables on success:
#   MAVSDK_FOUND          - True if the library was found
#   MAVSDK_INCLUDE_DIRS   - Include directories
#   MAVSDK_LIBRARIES      - Libraries to link against
#
# The script first tries pkg-config (recommended on Ubuntu systems where
# libmavsdk-dev is installed) and falls back to manual path searches.

find_package(PkgConfig QUIET)

if(PkgConfig_FOUND)
    pkg_check_modules(MAVSDK_PKG mavsdk QUIET)
endif()

# Hint search paths
set(_MAVSDK_HINT_INCLUDE
    ${MAVSDK_PKG_INCLUDE_DIRS}
    /usr/include
    /usr/local/include
)

set(_MAVSDK_HINT_LIB
    ${MAVSDK_PKG_LIBRARY_DIRS}
    /usr/lib
    /usr/local/lib
    /usr/lib/x86_64-linux-gnu
    /usr/local/lib/x86_64-linux-gnu
)

find_path(MAVSDK_INCLUDE_DIR
    NAMES mavsdk/mavsdk.h
    HINTS ${_MAVSDK_HINT_INCLUDE}
)

# Collect all libraries reported by pkg-config first.
set(MAVSDK_LIBRARIES ${MAVSDK_PKG_LIBRARIES})

if(NOT MAVSDK_LIBRARIES)
    # Fallback: find the core library and common plugins we rely on.
    set(_MAVSDK_LIB_NAMES
        mavsdk
        mavsdk_action
        mavsdk_offboard
        mavsdk_telemetry
        mavsdk_param
    )

    foreach(_lib ${_MAVSDK_LIB_NAMES})
        find_library(_MAVSDK_${_lib}_LIB
            NAMES ${_lib}
            HINTS ${_MAVSDK_HINT_LIB}
        )
        if(_MAVSDK_${_lib}_LIB)
            list(APPEND MAVSDK_LIBRARIES ${_MAVSDK_${_lib}_LIB})
        endif()
    endforeach()
endif()

set(MAVSDK_INCLUDE_DIRS ${MAVSDK_INCLUDE_DIR})
if(MAVSDK_PKG_INCLUDE_DIRS)
    list(APPEND MAVSDK_INCLUDE_DIRS ${MAVSDK_PKG_INCLUDE_DIRS})
    list(REMOVE_DUPLICATES MAVSDK_INCLUDE_DIRS)
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(MAVSDK
    REQUIRED_VARS MAVSDK_INCLUDE_DIRS MAVSDK_LIBRARIES
)

mark_as_advanced(MAVSDK_INCLUDE_DIR MAVSDK_LIBRARIES)
