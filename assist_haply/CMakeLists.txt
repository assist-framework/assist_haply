cmake_minimum_required(VERSION 3.10)
project(assist_haply)

set(CMAKE_CXX_STANDARD 20)

include_directories(src/ lib/)

# libhv links stdc++ by name: not found by find_library on every system (Ubuntu 26.04: only libstdc++.so.6 in the
# standard path), so the dependency check of Assist would disable hv and this plugin. It is the C++ runtime, always there.
assist_append_global_property(ASSIST_IMPORTED_DEPENDENCIES stdc++)
add_subdirectory(lib/libhv)
assist_mark_target_external(hv hv_static)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core hv nlohmann_json assist_haptics assist_robot REQUIRED)
find_package(nlohmann_json REQUIRED)   # header only: imported target nlohmann_json::nlohmann_json

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core hv nlohmann_json::nlohmann_json assist_haptics assist_robot)

assist_create_plugin(${PROJECT_NAME})
