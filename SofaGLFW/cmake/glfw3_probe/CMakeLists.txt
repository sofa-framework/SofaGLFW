# Probe for an installed glfw3 package without polluting the caller's scope.
#
# Non-GLOBAL imported targets are only visible in the directory that creates
# them (and its subdirectories). Running find_package() here therefore lets the
# parent inspect the found glfw without the imported 'glfw' target leaking into
# its scope, where it would clash with a fetched glfw if the installed one is
# rejected.
#
# Results returned to the parent scope:
#   SOFAGLFW_GLFW3_PROBE_FOUND - TRUE if a glfw3 package providing 'glfw' was found
#   SOFAGLFW_GLFW3_PROBE_TYPE  - TYPE property of the 'glfw' target (e.g. SHARED_LIBRARY, STATIC_LIBRARY)

# SOFA turns CMAKE_FIND_PACKAGE_TARGETS_GLOBAL on, which would make the imported
# target visible everywhere: disable it in this directory scope only.
set(CMAKE_FIND_PACKAGE_TARGETS_GLOBAL OFF)
find_package(glfw3 ${SOFAGLFW_GLFW3_MIN_VERSION} CONFIG QUIET)

if(glfw3_FOUND AND TARGET glfw)
    get_target_property(_sofaglfw_glfw_type glfw TYPE)
    set(SOFAGLFW_GLFW3_PROBE_FOUND TRUE PARENT_SCOPE)
    set(SOFAGLFW_GLFW3_PROBE_TYPE "${_sofaglfw_glfw_type}" PARENT_SCOPE)
else()
    set(SOFAGLFW_GLFW3_PROBE_FOUND FALSE PARENT_SCOPE)
    set(SOFAGLFW_GLFW3_PROBE_TYPE "" PARENT_SCOPE)
endif()
