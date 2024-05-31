cmake_minimum_required(VERSION 3.8)
project(lut_gen_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED HINTS "${Python3_SITELIB}")
# set(CMAKE_PREFIX_PATH "/home/mithril/franka_ros2_ws/install" ${CMAKE_PREFIX_PATH})
# include_directories("/home/mithril/franka_ros2_ws/src/frankx/include")
# link_directories("/usr/local/lib")
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)



#include_directories(
#  include
#  ${EIGEN3_INCLUDE_DIRS}
#  ${CMAKE_CURRENT_SOURCE_DIR}/../frankx/include 
  
#)

add_library(pandakin src/kinematics.cpp src/panda_kinematics.cpp)
ament_target_dependencies(pandakin Eigen3)

add_executable(lut_gen src/LUT_gen.cpp)
ament_target_dependencies(lut_gen rclcpp Eigen3)
target_link_libraries(lut_gen pandakin)


target_include_directories(
	pandakin
        PUBLIC
        include
        ${EIGEN3_INCLUDE_DIRS}
)
set_target_properties(pandakin PROPERTIES
    BUILD_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
    INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
)
ament_export_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

#add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/frankx )#${CMAKE_BINARY_DIR}/frankx_build
#target_link_libraries(lut_gen frankx)

target_include_directories(
  	lut_gen
        PUBLIC
        include/lut_gen_cpp
        ${EIGEN3_INCLUDE_DIRS}
        #${CMAKE_CURRENT_SOURCE_DIR}/frankx/include 
        #${CMAKE_CURRENT_SOURCE_DIR}/frankx/affx/include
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
install( TARGETS
lut_gen
LIBRARY DESTINATION lib/${PROJECT_NAME}
RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY include/
  DESTINATION include/lut_gen_cpp
  DESTINATION share/${PROJECT_NAME}
  
)


ament_package()
