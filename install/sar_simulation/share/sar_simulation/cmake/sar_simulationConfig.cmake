# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_sar_simulation_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED sar_simulation_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(sar_simulation_FOUND FALSE)
  elseif(NOT sar_simulation_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(sar_simulation_FOUND FALSE)
  endif()
  return()
endif()
set(_sar_simulation_CONFIG_INCLUDED TRUE)

# output package information
if(NOT sar_simulation_FIND_QUIETLY)
  message(STATUS "Found sar_simulation: 0.0.1 (${sar_simulation_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'sar_simulation' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT sar_simulation_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(sar_simulation_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${sar_simulation_DIR}/${_extra}")
endforeach()
