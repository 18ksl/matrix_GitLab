#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "PathPlannerCommon" for configuration ""
set_property(TARGET PathPlannerCommon APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(PathPlannerCommon PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libPathPlannerCommon.so.1.0.0"
  IMPORTED_SONAME_NOCONFIG "libPathPlannerCommon.so.1"
  )

list(APPEND _IMPORT_CHECK_TARGETS PathPlannerCommon )
list(APPEND _IMPORT_CHECK_FILES_FOR_PathPlannerCommon "${_IMPORT_PREFIX}/lib/libPathPlannerCommon.so.1.0.0" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
