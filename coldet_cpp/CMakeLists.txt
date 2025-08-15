cmake_minimum_required(VERSION 3.8)
project(coldet_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
# set(CMAKE_PREFIX_PATH "/home/mithril/franka_ros2_ws/install" ${CMAKE_PREFIX_PATH})
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ros2_vicon_cpp REQUIRED)
find_package(matrix_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(hpc_comm REQUIRED)

# link_directories(
# 	/usr/local/lib/
# 	)
#   include_directories(
#     /usr/local/include/
#     ${CMAKE_INSTALL_PREFIX}/lib
#     ${CMAKE_CURRENT_SOURCE_DIR}../RTPGHPC/libcomm/include
#     )

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
# add_executable(detector src/collisiondetection.cpp)
# ament_target_dependencies(detector rclcpp ros2_vicon_cpp tf2_ros visualization_msgs matrix_msgs)

add_executable(detector src/collisiondetection.cpp)
target_include_directories(detector PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(detector PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  detector
  "rclcpp"
  "std_msgs"
  "geometry_msgs"
  "tf2"
  "tf2_ros"
  "ros2_vicon_cpp"
  "matrix_msgs"
  "Eigen3"
  hpc_comm
)

add_executable(hpc_collision_detection src/hpc_collisiondetection.cpp)
ament_target_dependencies(hpc_collision_detection 
"rclcpp" 
"Eigen3" 
"ros2_vicon_cpp"
"tf2_ros"
"geometry_msgs"
"visualization_msgs"
"matrix_msgs"
hpc_comm
)

add_executable(test_p5_broadcaster src/test_P5_bcr.cpp)
ament_target_dependencies(test_p5_broadcaster 
"rclcpp"
"tf2"
"tf2_ros"
"geometry_msgs"
hpc_comm
)

add_executable(spline_visualizer src/test_ckin_posns.cpp)
ament_target_dependencies(spline_visualizer 
"rclcpp"
"tf2"
"tf2_ros"
"visualization_msgs"
"geometry_msgs"
hpc_comm
)

# add_executable(kalmanfilter src/kalmanfilter.cpp)
# ament_target_dependencies(kalmanfilter rclcpp Eigen3 ros2_vicon_cpp visualization_msgs)

# add_executable(dart_detector src/dartdetection.cpp)
# ament_target_dependencies(dart_detector rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros geometry_msgs visualization_msgs matrix_msgs)

add_executable(dart_pub src/dart_pub.cpp)
ament_target_dependencies(dart_pub rclcpp Eigen3 ros2_vicon_cpp geometry_msgs visualization_msgs matrix_msgs)

# Add HPCkin library first
# add_library(HPCkin ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/hpc/src/pathgen/analytic_ikin.c)
# target_include_directories(HPCkin PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/hpc/include)

# add_library(HPCcommon ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/libcomm/src/grid.c)
# target_include_directories(HPCcommon PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/libcomm/include)

# add_library(HPCcollision ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/hpc/src/pathgen/collision.c)
# target_include_directories(HPCcollision PUBLIC 
#     ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/hpc/include
#     ${CMAKE_CURRENT_SOURCE_DIR}/../RTPGHPC/libcomm/include
# )
# target_compile_definitions(HPCcollision PUBLIC NO_MPI)

# Link the libraries in the correct order
# target_link_libraries(HPCkin HPCcommon)
# target_link_libraries(HPCcollision HPCcommon HPCkin)
target_link_libraries(hpc_collision_detection hpc_comm::hpc_comm)

# rosidl_target_interfaces(kalmanfilter
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# rosidl_target_interfaces(dart_detector
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# rosidl_target_interfaces(dart_pub
#   ${PROJECT_NAME} "rosidl_typesupport_cpp")

# ament_export_dependencies(rosidl_default_runtime)

# target_include_directories(
#   kalmanfilter
#         PUBLIC
#         include
#         ${EIGEN3_INCLUDE_DIRS}

# )
target_include_directories(
	      detector
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
        ${tf2_ros_INCLUDE_DIRS} 
        ${hpc_comm_INCLUDE_DIRS}
)
# target_include_directories(
# 	dart_detector
#         PUBLIC
#         include
#         ${EIGEN3_INCLUDE_DIRS}
#         ${tf2_ros_INCLUDE_DIRS} 
#         ${hpc_comm_INCLUDE_DIRS}
# )



target_include_directories(
  hpc_collision_detection
  PUBLIC
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${tf2_ros_INCLUDE_DIRS}
  ${hpc_comm_INCLUDE_DIRS}  # Add this line
)

target_include_directories(
  test_p5_broadcaster
  PUBLIC
  include
  ${tf2_ros_INCLUDE_DIRS}
)

target_include_directories(
  spline_visualizer
  PUBLIC
  include
  ${tf2_ros_INCLUDE_DIRS}
)

target_include_directories(
	dart_pub
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
        ${tf2_ros_INCLUDE_DIRS} 
        ${hpc_comm_INCLUDE_DIRS}
)

# target_include_directories(
# 	detector
#         PUBLIC
#         include
#         ${EIGEN3_INCLUDE_DIRS}
#         ${tf2_ros_INCLUDE_DIRS} 
# )
ament_export_include_directories(include)

install(TARGETS
  #dart_detector 
  dart_pub detector hpc_collision_detection test_p5_broadcaster spline_visualizer #kalmanfilter 
  DESTINATION lib/${PROJECT_NAME}
  )

install(
  DIRECTORY include/ launch
  DESTINATION include/coldet_cpp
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
