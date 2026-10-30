cmake_minimum_required(VERSION 3.10)
project(assist_haply_gl)

set(CMAKE_CXX_STANDARD 20)

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_haply REQUIRED)
find_package(assist_gl REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_haply assist_gl)
# meshes (OBJ) of the plugin, registered under "Haply/"
target_compile_definitions(${PROJECT_NAME} PRIVATE ASSIST_HAPLY_GL_MESHES="${CMAKE_CURRENT_SOURCE_DIR}/meshes")

assist_create_plugin(${PROJECT_NAME}
    description [[3D model of the Inverse3 block in the OpenGL views]]
    persistence [[silent]]
    auto-load [[
assist_haply
assist_gl
]])
