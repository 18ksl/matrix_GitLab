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

# ---- HPCcommon: static library built from grid.c ----
add_library(HPCcommon
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/src/grid.c
)
target_include_directories(HPCcommon PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/include
)

# ---- HPCcollision: static library built from collision.c ----
add_library(HPCcollision
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/src/pathgen/collision.c
)
target_include_directories(HPCcollision PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/include
  ${CMAKE_SOURCE_DIR}/src/hpc_comm/RTPGHPC/hpc/include
)

# Suppress warnings from C code
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(HPCcommon PRIVATE -w)
elseif(MSVC)
  target_compile_options(HPCcommon PRIVATE /w)
endif()

# ---- RTPGHPC: static library from precompiled .o files ----
file(GLOB_RECURSE RTPG_OBJS
  "${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/build/CMakeFiles/pathPlanner.dir/src/*.o"
)

add_library(RTPGHPC STATIC ${RTPG_OBJS})
set_target_properties(RTPGHPC PROPERTIES LINKER_LANGUAGE C)
target_include_directories(RTPGHPC PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/include
)
target_compile_definitions(RTPGHPC PUBLIC NO_MPI)
target_link_libraries(RTPGHPC HPCcommon HPCcollision)

# ---- Executables ----
add_executable(dart2voxel_conv src/dart2voxel_conv.cpp)
ament_target_dependencies(dart2voxel_conv rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs matrix_msgs)
target_include_directories(dart2voxel_conv PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(dart2voxel_conv HPCcommon HPCcollision RTPGHPC)

add_executable(blaster2voxel_conv src/blaster2voxel_conv.cpp)
ament_target_dependencies(blaster2voxel_conv rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs)
target_include_directories(blaster2voxel_conv PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(blaster2voxel_conv HPCcommon HPCcollision RTPGHPC)

add_executable(test_client src/test_client.cpp)
ament_target_dependencies(test_client rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs sensor_msgs matrix_msgs)
target_include_directories(test_client PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(test_client HPCcommon HPCcollision RTPGHPC)

add_executable(search_node src/search.cpp)
ament_target_dependencies(search_node rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs sensor_msgs matrix_msgs visualization_msgs)
target_include_directories(search_node PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
)
target_link_libraries(search_node HPCcommon HPCcollision RTPGHPC)

# ---- Install targets ----
install(TARGETS
  search_node
  test_client
  dart2voxel_conv
  blaster2voxel_conv
  RTPGHPC
  HPCcommon
  HPCcollision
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
  # ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/libcomm/include
  ${CMAKE_CURRENT_SOURCE_DIR}/RTPGHPC/hpc/include
)
ament_export_targets(RTPGHPCTargets HAS_LIBRARY_TARGET)
ament_export_libraries(RTPGHPC HPCcommon HPCcollision)

install(TARGETS RTPGHPC HPCcommon HPCcollision
  EXPORT RTPGHPCTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# ---- Testing (optional) ----
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
