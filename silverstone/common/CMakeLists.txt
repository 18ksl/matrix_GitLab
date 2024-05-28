cmake_minimum_required(VERSION 3.2.1)

project(PathPlannerCommon VERSION 1.0.0 LANGUAGES C)

if(POLICY CMP0079)
    cmake_policy(SET CMP0079 NEW)
endif()

set(SHARED_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(SHARED_SOURCE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src)

file(GLOB_RECURSE SHARED_INCLUDE_FILES ${SHARED_INCLUDE_DIR}/*.h)
file(GLOB_RECURSE SHARED_SOURCE_FILES ${SHARED_SOURCE_DIR}/*.c)

add_library(${PROJECT_NAME} SHARED ${SHARED_INCLUDE_FILES} ${SHARED_SOURCE_FILES})

target_include_directories(${PROJECT_NAME} PUBLIC ${SHARED_INCLUDE_DIR})

set_target_properties(${PROJECT_NAME} PROPERTIES
    C_STANDARD 99
    C_STANDARD_REQUIRED YES
    C_EXTENSIONS NO
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
    PUBLIC_HEADER "${PROJECT_NAME}"
)

include_directories(
    /home/jc204/.local/include/
)

link_directories(
    /home/jc204/.local/lib/
    # /home/jc204/.local/include
)

find_package(Protobuf REQUIRED)
target_link_libraries(${PROJECT_NAME} PRIVATE protobuf::libprotobuf)
target_link_libraries(${PROJECT_NAME} PRIVATE protobuf-c)
