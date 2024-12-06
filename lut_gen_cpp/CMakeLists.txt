cmake_minimum_required(VERSION 3.8)
project(lut_gen_cpp)

# Add common compiler options
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED HINTS "${Python3_SITELIB}")
find_package(ros2_vicon_cpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Add subdirectory for franky
add_subdirectory(franky)

# add_library(pandakin src/kinematics.cpp src/panda_kinematics.cpp)
# ament_target_dependencies(pandakin Eigen3)

# add_executable(ikin src/LUT_gen.cpp)
# ament_target_dependencies(ikin Eigen3 rclcpp)
# target_link_libraries(ikin pandakin)

# set_target_properties(pandakin PROPERTIES
#     BUILD_RPATH "${CMAKE_BUILD_PREFIX}/lib"
#     INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
# )

# target_include_directories(
# 	pandakin
#         PUBLIC
#         include
#         ${EIGEN3_INCLUDE_DIRS}
# )
add_executable(christmas src/christmas.cpp)
ament_target_dependencies(christmas Eigen3)

target_link_libraries(christmas franky)


install(TARGETS
  christmas
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(testfranky src/testfranky.cpp)
ament_target_dependencies(testfranky Eigen3)

# Link the franky library to the testfranky executable
target_link_libraries(testfranky franky)

add_library(fkin SHARED src/fkin.cpp)
ament_target_dependencies(fkin Eigen3)

# add_executable(searchresp src/search_resp.cpp)
# ament_target_dependencies(searchresp rclcpp Eigen3 ros2_vicon_cpp tf2 tf2_ros)
# target_link_libraries(searchresp fkin)
# target_link_libraries(searchresp franky)

set_target_properties(fkin PROPERTIES
    BUILD_RPATH "${CMAKE_BUILD_PREFIX}/lib"
    INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
)

target_include_directories(
  fkin 
        PUBLIC 
        include 
        ${EIGEN3_INCLUDE_DIRS}
)



# set_target_properties(fkin PROPERTIES
#     BUILD_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
#     INSTALL_RPATH "${CMAKE_INSTALL_PREFIX}/lib"
# )


# Include directories for the executable
target_include_directories(
  testfranky
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include/lut_gen_cpp
  ${EIGEN3_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/franky/include/
  ${CMAKE_CURRENT_SOURCE_DIR}/franky/examples/
)

target_include_directories(
  christmas
  PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include/lut_gen_cpp
  ${EIGEN3_INCLUDE_DIRS}
  ${CMAKE_CURRENT_SOURCE_DIR}/franky/include/
  ${CMAKE_CURRENT_SOURCE_DIR}/franky/examples/
)

# target_include_directories(
#   ikin
#   PUBLIC
#   #${CMAKE_CURRENT_SOURCE_DIR}
#   #${CMAKE_CURRENT_SOURCE_DIR}/include/lut_gen_cpp
#   ${EIGEN3_INCLUDE_DIRS}

# )

# target_include_directories(
#   searchresp
#   PUBLIC
#   include
#   ${EIGEN3_INCLUDE_DIRS}
#   # include/lut_gen_cpp
# )

# Export include directories
ament_export_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)

# Install the executable
#install(
#  TARGETS 
#  # testfrankx 
#  testfranky
#  ikin
#  DESTINATION lib/${PROJECT_NAME}
#)
install(TARGETS
# ikin
testfranky
# searchresp
DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS fkin
  LIBRARY DESTINATION lib
)

install(
  DIRECTORY include/
  # DESTINATION include/lut_gen_cpp
  DESTINATION share/${PROJECT_NAME}
  
)



if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
