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
find_package(vicontransformpub_cpp REQUIRED)
find_package(kinematics REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

add_library(libgrid src/amanatidesWooAlgorithm.cpp)
ament_target_dependencies(libgrid rclcpp Eigen3 messages_cpp)
target_include_directories(libgrid PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

add_executable(hpc_comm_node src/hpc_comm.cpp)
ament_target_dependencies(hpc_comm_node rclcpp Eigen3 messages_cpp vicontransformpub_cpp tf2 tf2_ros geometry_msgs)

target_link_libraries(hpc_comm_node libgrid)

target_include_directories(
	libgrid
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
        ${tf2_ros_INCLUDE_DIRS}

)
#add_executable(iktest src/franka_ik_test.cpp)
#ament_target_dependencies(iktest rclcpp Eigen3 kinematics)
#target_include_directories(iktest
#        PUBLIC
#        include
#        ${EIGEN3_INCLUDE_DIRS})

install(DIRECTORY include/
  DESTINATION include/
)

install(TARGETS
hpc_comm_node
#iktest
DESTINATION lib/${PROJECT_NAME})

#install(
#DIRECTORY include/ launch
#DESTINATION include/hpc_comm
#DESTINATION share/${PROJECT_NAME}
#)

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
