cmake_minimum_required(VERSION 3.8)
project(vicontransformpub_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ros2_vicon_cpp REQUIRED)
find_package(matrix_msgs REQUIRED)
find_package(hpc_comm REQUIRED)
find_package(ruckig REQUIRED)


add_executable(gridtransform src/gridtransform_bcr.cpp)
ament_target_dependencies(gridtransform rclcpp geometry_msgs ros2_vicon_cpp matrix_msgs tf2 tf2_ros hpc_comm)

add_executable(transform_pub src/transform_pub.cpp)
ament_target_dependencies(transform_pub rclcpp geometry_msgs)

add_executable(cyl_pub src/cyl_pub.cpp)
ament_target_dependencies(cyl_pub rclcpp geometry_msgs tf2_ros visualization_msgs ros2_vicon_cpp matrix_msgs)

add_library(libblasterpub src/blasterpub.cpp)
ament_target_dependencies(libblasterpub Eigen3 rclcpp geometry_msgs ros2_vicon_cpp matrix_msgs tf2 tf2_ros visualization_msgs)
include_directories(libblasterpub include)
add_executable(blasterpub src/blasterpub_node.cpp)
ament_target_dependencies(blasterpub Eigen3 rclcpp geometry_msgs ros2_vicon_cpp matrix_msgs tf2 tf2_ros visualization_msgs)
target_link_libraries(blasterpub libblasterpub)

add_executable(mocaptransform_bcr src/mocaptransform_bcr.cpp)
ament_target_dependencies(mocaptransform_bcr rclcpp geometry_msgs ros2_vicon_cpp matrix_msgs tf2 tf2_ros)

add_executable(test_ruckig src/test_ruckig_controller.cpp)
ament_target_dependencies(test_ruckig rclcpp)
target_link_libraries(test_ruckig ruckig::ruckig)

target_include_directories(
	libblasterpub
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)
ament_export_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

target_include_directories(
	transform_pub
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)

target_include_directories(
	cyl_pub
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}

)

target_include_directories(
	mocaptransform_bcr
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)

target_include_directories(
	gridtransform
        PUBLIC
        include
        include/vicontransformpub_cpp
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)

target_include_directories(
	gridtransform
        PUBLIC
        include
        include/vicontransformpub_cpp
        ${EIGEN3_INCLUDE_DIRS}
	${tf2_ros_INCLUDE_DIRS}
)

install(TARGETS
transform_pub
blasterpub
mocaptransform_bcr
cyl_pub
gridtransform
test_ruckig
DESTINATION lib/${PROJECT_NAME})



install(
DIRECTORY include/ launch
DESTINATION include/vicontransformpub_cpp
DESTINATION share/${PROJECT_NAME}
)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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
