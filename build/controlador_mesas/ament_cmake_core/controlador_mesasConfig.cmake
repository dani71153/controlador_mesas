# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_controlador_mesas_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED controlador_mesas_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(controlador_mesas_FOUND FALSE)
  elseif(NOT controlador_mesas_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(controlador_mesas_FOUND FALSE)
  endif()
  return()
endif()
set(_controlador_mesas_CONFIG_INCLUDED TRUE)

# output package information
if(NOT controlador_mesas_FIND_QUIETLY)
  message(STATUS "Found controlador_mesas: 0.0.0 (${controlador_mesas_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'controlador_mesas' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT controlador_mesas_DEPRECATED_QUIET)
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(controlador_mesas_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${controlador_mesas_DIR}/${_extra}")
endforeach()
