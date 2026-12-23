cmake_minimum_required(VERSION 3.10)
project(assist_haply)

set(CMAKE_CXX_STANDARD 20)

include_directories(src/ lib/)

add_assist_exlib(libhv)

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
