cmake_minimum_required(VERSION 3.8)
project(common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(SHARED_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include/common)
set(SHARED_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src)

file(GLOB_RECURSE SHARED_INCLUDE_FILES ${SHARED_INCLUDE_DIR}/*.h)
file(GLOB_RECURSE SHARED_SOURCE_FILES ${SHARED_SOURCE_DIR}/*.c)

find_package(ament_cmake REQUIRED)

include_directories(
    /home/mithril/.local/include/
    include/common 
    include
)

link_directories(
    /home/mithril/.local/lib/
    ~/.local/lib/
    /usr/lib/
    # /home/jc204/.local/include
)
add_library(${PROJECT_NAME} SHARED ${SHARED_INCLUDE_FILES} ${SHARED_SOURCE_FILES})

target_include_directories(${PROJECT_NAME} PUBLIC 
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/common>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

set_target_properties(${PROJECT_NAME} PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS NO
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
    PUBLIC_HEADER "${SHARED_INCLUDE_FILES}"
)

# Export the library for other projects
export(TARGETS ${PROJECT_NAME} FILE "${CMAKE_BINARY_DIR}/${PROJECT_NAME}Config.cmake")

install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Config
   LIBRARY DESTINATION lib
   ARCHIVE DESTINATION lib
   RUNTIME DESTINATION bin
   INCLUDES DESTINATION include
   PUBLIC_HEADER DESTINATION include/${PROJECT_NAME}
)
install(EXPORT ${PROJECT_NAME}Config DESTINATION lib/cmake/${PROJECT_NAME})
# ament_export_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include/common)

# install(TARGETS
#   DESTINATION lib/${PROJECT_NAME})
# install(
#   DIRECTORY include/
#   DESTINATION include
# )


ament_package()
