cmake_minimum_required(VERSION 3.10)
project(assist_haply)

set(CMAKE_CXX_STANDARD 20)
add_compile_options(-Wall -Wextra -Wpedantic)

include_directories(src/ lib/)

add_subdirectory(lib/libhv)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core hv nlohmann_json assist_haptics REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core hv nlohmann_json assist_haptics)

assist_create_plugin(${PROJECT_NAME})
