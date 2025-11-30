# generated from ament/cmake/core/templates/nameConfig.cmake.in

# prevent multiple inclusion
if(_ares_usb_CONFIG_INCLUDED)
  # ensure to keep the found flag the same
  if(NOT DEFINED ares_usb_FOUND)
    # explicitly set it to FALSE, otherwise CMake will set it to TRUE
    set(ares_usb_FOUND FALSE)
  elseif(NOT ares_usb_FOUND)
    # use separate condition to avoid uninitialized variable warning
    set(ares_usb_FOUND FALSE)
  endif()
  return()
endif()
set(_ares_usb_CONFIG_INCLUDED TRUE)

# output package information
if(NOT ares_usb_FIND_QUIETLY)
  message(STATUS "Found ares_usb: 0.0.0 (${ares_usb_DIR})")
endif()

# warn when using a deprecated package
if(NOT "" STREQUAL "")
  set(_msg "Package 'ares_usb' is deprecated")
  # append custom deprecation text if available
  if(NOT "" STREQUAL "TRUE")
    set(_msg "${_msg} ()")
  endif()
  # optionally quiet the deprecation message
  if(NOT ${ares_usb_DEPRECATED_QUIET})
    message(DEPRECATION "${_msg}")
  endif()
endif()

# flag package as ament-based to distinguish it after being find_package()-ed
set(ares_usb_FOUND_AMENT_PACKAGE TRUE)

# include all config extra files
set(_extras "")
foreach(_extra ${_extras})
  include("${ares_usb_DIR}/${_extra}")
endforeach()
