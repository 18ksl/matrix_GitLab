cmake_minimum_required(VERSION 3.8)
project(hpc_comm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(messages_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vicontransformpub_cpp REQUIRED)
find_package(kinematics REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
#find_package(Protobuf REQUIRED)
include_directories(${PROTOBUF_INCLUDE_DIR})

#add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../common ${CMAKE_CURRENT_SOURCE_DIR}/../common/build)

link_directories(
	/usr/local/lib/
	)
include_directories(
	/usr/local/include/
  ${CMAKE_INSTALL_PREFIX}/lib

	)

add_library(libgrid src/amanatidesWooAlgorithm.cpp)
ament_target_dependencies(libgrid rclcpp Eigen3 messages_cpp)
target_include_directories(libgrid PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(blaster2voxel_conv src/blaster2voxel_conv.cpp)
ament_target_dependencies(blaster2voxel_conv rclcpp Eigen3 messages_cpp vicontransformpub_cpp tf2 tf2_ros geometry_msgs visualization_msgs)

add_executable(search_node src/search.cpp)
ament_target_dependencies(search_node rclcpp Eigen3 messages_cpp vicontransformpub_cpp tf2 tf2_ros geometry_msgs sensor_msgs)

add_executable(gridtransform src/gridtransform_bcr.cpp)
ament_target_dependencies(gridtransform rclcpp geometry_msgs messages_cpp tf2 tf2_ros)


target_link_libraries(search_node HPCclient pthread libgrid)

target_link_libraries(blaster2voxel_conv HPCclient libgrid)

target_include_directories(
	libgrid
        PUBLIC
        include
        include/hpc_comm
        ${EIGEN3_INCLUDE_DIRS}
        ${tf2_ros_INCLUDE_DIRS}

)
target_include_directories(
	gridtransform
        PUBLIC
        include/hpc_comm
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)

target_include_directories(
	blaster2voxel_conv
        PUBLIC
        include/hpc_comm
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)

# add_executable(search_server src/search_server.cpp)
# ament_target_dependencies(search_server rclcpp messages_cpp Eigen3 geometry_msgs )

# add_executable(search_client src/search_client.cpp)
# ament_target_dependencies(search_client rclcpp messages_cpp Eigen3 geometry_msgs )


add_library(HPCclient src/comms.cpp src/narval.pb.cc)
ament_target_dependencies(HPCclient rclcpp)
target_include_directories(HPCclient 
  PUBLIC 
        ${CMAKE_CURRENT_SOURCE_DIR}/include/ 
        ${CMAKE_CURRENT_SOURCE_DIR}/../common/include
        ${CMAKE_CURRENT_SOURCE_DIR}/include/hpc_comm 
        ${INCLUDE_DIRECTORIES}
)



include_directories(/home/mithril)
#add_executable(iktest src/franka_ik_test.cpp)
#ament_target_dependencies(iktest rclcpp Eigen3 kinematics)
#target_include_directories(iktest
#        PUBLIC
#        include
#        ${EIGEN3_INCLUDE_DIRS})

# install(
#   DIRECTORY include/
#   DESTINATION include/
# )

install(TARGETS  search_node gridtransform blaster2voxel_conv
LIBRARY DESTINATION lib/${PROJECT_NAME}
RUNTIME DESTINATION lib/${PROJECT_NAME})

link_directories(${CMAKE_INSTALL_PREFIX}/lib)

install(
DIRECTORY include/
DESTINATION include/hpc_comm
DESTINATION share/${PROJECT_NAME}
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
