cmake_minimum_required(VERSION 3.8)
project(hpc_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ros2_vicon_cpp REQUIRED)
find_package(matrix_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# Add include paths
include_directories(
  include
  include/hpc_comm
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/include
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/include
)

# ---- RTPGHPC libcomm library ----
# Collect all libcomm source files
file(GLOB_RECURSE LIBCOMM_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/src/*.c
)

# Create the libcomm static library
add_library(rtpghpc_libcomm STATIC ${LIBCOMM_SOURCES})
target_include_directories(rtpghpc_libcomm PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/include>
  $<INSTALL_INTERFACE:include/hpc_comm/libcomm>
)

# Suppress warnings from C code for libcomm
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(rtpghpc_libcomm PRIVATE -w)
elseif(MSVC)
  target_compile_options(rtpghpc_libcomm PRIVATE /w)
endif()

# Define NO_MPI for libcomm library
target_compile_definitions(rtpghpc_libcomm PUBLIC NO_MPI)

# Note: All hpc components are MPI-dependent and have been excluded
# Only libcomm components are available for non-MPI builds

# ---- Legacy HPCcommon library (for backward compatibility) ----
add_library(HPCcommon
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/src/grid.c
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/src/analytic_ikin.c
)
target_include_directories(HPCcommon PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/include>
  $<INSTALL_INTERFACE:include>
)

# Suppress warnings from C code
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(HPCcommon PRIVATE -w)
elseif(MSVC)
  target_compile_options(HPCcommon PRIVATE /w)
endif()

# Define NO_MPI for HPCcommon library
target_compile_definitions(HPCcommon PUBLIC NO_MPI)

# Note: pathPlanner library is MPI-dependent and has been excluded

# Install the headers (excluding all MPI-dependent hpc headers)
install(DIRECTORY RTPGHPC/hpc/include/
  DESTINATION include/hpc_comm/hpc/
  FILES_MATCHING PATTERN "*.h"
  PATTERN "aml.h" EXCLUDE
  PATTERN "main.h" EXCLUDE
  PATTERN "graphgen.h" EXCLUDE
  PATTERN "kinematics.h" EXCLUDE
  PATTERN "pseudojacobian.h" EXCLUDE
)
install(DIRECTORY RTPGHPC/hpc/include/
  DESTINATION include/hpc_comm/hpc/
  FILES_MATCHING PATTERN "*.h"
  PATTERN "aml.h" EXCLUDE
  PATTERN "main.h" EXCLUDE
  PATTERN "graphgen.h" EXCLUDE
  PATTERN "kinematics.h" EXCLUDE
  PATTERN "pseudojacobian.h" EXCLUDE
)

# Install the libraries (only libcomm since hpc is MPI-dependent)
install(TARGETS rtpghpc_libcomm HPCcommon
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install the libcomm headers
install(DIRECTORY RTPGHPC/libcomm/include/
  DESTINATION include/hpc_comm/
  FILES_MATCHING PATTERN "*.h"
)

# Create an interface library that other packages can link against
add_library(${PROJECT_NAME} INTERFACE)

# Set include directories for the interface (libcomm + collision.h from hpc)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/include>
  $<INSTALL_INTERFACE:include/hpc_comm>
)

# Link libraries to the interface (only libcomm since hpc is MPI-dependent)
target_link_libraries(${PROJECT_NAME} INTERFACE 
  rtpghpc_libcomm 
  HPCcommon
)

# Install the interface library
install(TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
)

# Export for other packages (only libcomm since hpc is MPI-dependent)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_include_directories(include/hpc_comm)
ament_export_libraries(rtpghpc_libcomm HPCcommon)

# ---- Executables ----
add_executable(dart2voxel_conv src/dart2voxel_conv.cpp)
ament_target_dependencies(dart2voxel_conv rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs matrix_msgs)
target_include_directories(dart2voxel_conv PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(dart2voxel_conv HPCcommon rtpghpc_libcomm)

add_executable(blaster2voxel_conv src/blaster2voxel_conv.cpp)
ament_target_dependencies(blaster2voxel_conv rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs)
target_include_directories(blaster2voxel_conv PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(blaster2voxel_conv HPCcommon rtpghpc_libcomm)

add_executable(test_client src/test_client.cpp)
ament_target_dependencies(test_client rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs sensor_msgs matrix_msgs)
target_include_directories(test_client PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(test_client HPCcommon rtpghpc_libcomm)

add_executable(search_node src/search.cpp)
ament_target_dependencies(search_node rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs sensor_msgs matrix_msgs visualization_msgs)
target_include_directories(search_node PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(search_node HPCcommon rtpghpc_libcomm)

# add_executable(reset_position src/reset_position.cpp)
# ament_target_dependencies(reset_position rclcpp matrix_msgs tf2 tf2_ros geometry_msgs)
# target_include_directories(reset_position PRIVATE
#   ${tf2_ros_INCLUDE_DIRS}
# )

# ---- Install targets ----
install(TARGETS
  search_node
  test_client
  dart2voxel_conv
  blaster2voxel_conv
  # reset_position
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# ---- Install headers ----
install(
  DIRECTORY include/
  DESTINATION include/
)

# ---- Export headers and libraries for downstream packages ----
ament_export_include_directories(
  include
)

# ---- Testing (optional) ----
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
