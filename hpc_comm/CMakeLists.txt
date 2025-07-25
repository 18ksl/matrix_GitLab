cmake_minimum_required(VERSION 3.8)
project(hpc_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ros2_vicon_cpp REQUIRED)
find_package(matrix_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# find_package(vicontransformpub_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
# find_package(PathPlannerCommon REQUIRED)
#find_package(Protobuf REQUIRED)
include_directories(${PROTOBUF_INCLUDE_DIR})


#add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../common ${CMAKE_CURRENT_SOURCE_DIR}/../common/build)
# add_library(HPCkin src/kinematics.cpp)
# target_include_directories(HPCkin PUBLIC include)
# target_link_libraries(HPCkin PUBLIC HPCcommon)

link_directories(
	/usr/local/lib/
	)

include_directories(
	/usr/local/include/
  ${CMAKE_INSTALL_PREFIX}/lib
  ${CMAKE_CURRENT_SOURCE_DIR}../RTPGHPC/libcomm/include
	)
add_executable(dart2voxel_conv src/dart2voxel_conv.cpp)
ament_target_dependencies(dart2voxel_conv rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs matrix_msgs)


add_executable(blaster2voxel_conv src/blaster2voxel_conv.cpp)
ament_target_dependencies(blaster2voxel_conv rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs)

add_executable(test_client src/test_client.cpp)
ament_target_dependencies(test_client rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs sensor_msgs matrix_msgs)

add_executable(search_node src/search.cpp)
ament_target_dependencies(search_node rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs sensor_msgs matrix_msgs visualization_msgs)

add_library(HPCcommon ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/libcomm/src/grid.c)
target_include_directories(HPCcommon PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/libcomm/include
)
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(HPCcommon PRIVATE -w)
elseif(MSVC)
  target_compile_options(HPCcommon PRIVATE /w)
endif()

add_library(HPCkin ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/hpc/src/pathgen/analytic_ikin.c)
target_include_directories(HPCkin PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/hpc/include
)
target_compile_definitions(HPCkin PUBLIC NO_MPI)
target_link_libraries(HPCkin HPCcommon)
target_link_libraries(search_node HPCcommon HPCkin)
target_link_libraries(dart2voxel_conv HPCcommon HPCkin)
target_link_libraries(blaster2voxel_conv HPCcommon HPCkin)



target_include_directories(
	search_node
        PUBLIC
        include
        include/hpc_comm
        ${EIGEN3_INCLUDE_DIRS}
	      ${tf2_ros_INCLUDE_DIRS}
        # ${CMAKE_CURRENT_SOURCE_DIR}/../matrix/common/include

)

target_include_directories(test_client PUBLIC include include/hpc_comm ${tf2_INCLUDE_DIRS} )

# target_link_libraries(blaster2voxel_conv grid)

target_include_directories(
	dart2voxel_conv
        PUBLIC
        include/hpc_comm
        include
        ${EIGEN3_INCLUDE_DIRS}
        ${tf2_ros_INCLUDE_DIRS}
        # ${CMAKE_CURRENT_SOURCE_DIR}/../matrix/common/include

)

target_include_directories(
	blaster2voxel_conv
        PUBLIC
        include/hpc_comm
        include
        ${EIGEN3_INCLUDE_DIRS}
        ${tf2_ros_INCLUDE_DIRS}
        # ${CMAKE_CURRENT_SOURCE_DIR}/../matrix/common/include

)

include_directories(/home/mithril)

install(TARGETS search_node test_client dart2voxel_conv blaster2voxel_conv
LIBRARY DESTINATION lib/${PROJECT_NAME}
RUNTIME DESTINATION lib/${PROJECT_NAME})

ament_export_include_directories(include)

install(
DIRECTORY include/
DESTINATION include/
# DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
