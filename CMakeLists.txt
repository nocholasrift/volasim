cmake_minimum_required(VERSION 3.20)
project(volasim C CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_SOURCE_DIR}/cmake")

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/$<CONFIGURATION>")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/$<CONFIGURATION>")

add_subdirectory(third_party/SDL EXCLUDE_FROM_ALL)
add_subdirectory(third_party/JoltPhysics/Build EXCLUDE_FROM_ALL)
add_subdirectory(third_party/pugixml EXCLUDE_FROM_ALL)
# Vendor libzmq so cppzmq (header-only) finds its backing library as an in-tree
# target instead of a system package — cppzmq skips find_package when the
# libzmq-static target already exists. Static build keeps volasim a single binary.
set(BUILD_SHARED OFF CACHE BOOL "" FORCE)
set(BUILD_STATIC ON CACHE BOOL "" FORCE)
set(BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(WITH_PERF_TOOL OFF CACHE BOOL "" FORCE)
set(WITH_DOCS OFF CACHE BOOL "" FORCE)
set(WITH_TLS OFF CACHE BOOL "" FORCE)
set(ENABLE_DRAFTS OFF CACHE BOOL "" FORCE)
set(ENABLE_CPACK OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/libzmq EXCLUDE_FROM_ALL)

# cppzmq registers its own ctest entry for a target we never build, which then
# reports as a failure in every ctest run
set(CPPZMQ_BUILD_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/cppzmq EXCLUDE_FROM_ALL)
add_subdirectory(third_party/assimp EXCLUDE_FROM_ALL)

add_subdirectory(third_party/volasim-msgs)

find_package(absl REQUIRED CONFIG)
find_package(OpenGL REQUIRED)
find_package(glm REQUIRED)
find_package(GLUT REQUIRED)
find_package(Eigen3 REQUIRED)

add_subdirectory(controller)
add_subdirectory(standalone)
add_subdirectory(volasim_node)
add_subdirectory(src/gui)


file(GLOB SHADER_FILES
  "${CMAKE_SOURCE_DIR}/definitions/shaders/*.vert"
  "${CMAKE_SOURCE_DIR}/definitions/shaders/*.frag"
)
set(GENERATED_SHADER_HEADER "${CMAKE_BINARY_DIR}/generated/shaders.h")
add_custom_command(
  OUTPUT "${GENERATED_SHADER_HEADER}"
  COMMAND ${CMAKE_COMMAND}
    -DSHADER_DIR=${CMAKE_SOURCE_DIR}/definitions/shaders
    -DOUTPUT=${GENERATED_SHADER_HEADER}
    -P ${CMAKE_SOURCE_DIR}/cmake/embed_shaders.cmake
  DEPENDS ${SHADER_FILES} ${CMAKE_SOURCE_DIR}/cmake/embed_shaders.cmake
  COMMENT "Embedding shaders into shaders.h"
)
add_custom_target(embed_shaders DEPENDS "${GENERATED_SHADER_HEADER}")

include_directories(
  include/
  ${CMAKE_BINARY_DIR}/generated
  ${cppzmq_INCLUDE_DIRS}
  ${assimp_INCLUDE_DIRS}
)

add_executable(volasim
  src/main.cpp
  src/glad/glad.c
  src/comms/zmq_server.cpp
  src/simulation/simulation.cpp
  src/simulation/mesh_renderable.cpp
  src/simulation/xml_parser.cpp
  src/simulation/xml_template.cpp
  src/simulation/entity.cpp
  src/simulation/world_buffer.cpp
  src/simulation/shape_renderable.cpp
  src/simulation/overlay_renderer.cpp
  src/simulation/tube_shape.cpp
  src/simulation/camera_feed.cpp
  src/simulation/physics_interface.cpp
  src/simulation/camera.cpp
  src/vehicles/drone.cpp
  src/event/event_dispatcher.cpp
)
target_link_libraries(volasim
  PRIVATE 
  SDL3::SDL3
  Jolt::Jolt
  pugixml
  ${OPENGL_LIBRARIES}
  ${GLUT_LIBRARIES}
  Eigen3::Eigen
  ${GLM_LIBRARIES}
  cppzmq-static
  volasim_msgs
  assimp
  volasim_gui
)
add_dependencies(volasim embed_shaders)
set_target_properties(volasim PROPERTIES CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON)
target_compile_definitions(volasim PRIVATE GLM_ENABLE_EXPERIMENTAL GL_SILENCE_DEPRECATION GLUT_SILENCE_DEPRECATION)

if(APPLE)
  target_compile_definitions(volasim PRIVATE USE_APPLE_OPENGL_HEADERS)
endif()

enable_testing()
add_subdirectory(tests)

# The assets go next to the executable: when the sim is started from a
# directory with no definitions/ of its own, it runs from there (asset_root.h).
add_custom_target(copy_assets
  COMMAND ${CMAKE_COMMAND} -E copy_directory ${CMAKE_SOURCE_DIR}/definitions ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}/definitions
)
add_dependencies(volasim copy_assets)

# build/setup.sh puts these on PATH as volasim, volasim-lee-control, ... so the
# Procfile can name them instead of holding paths.
include(cmake/volasim_add_to_path.cmake)
volasim_add_to_path(volasim lee-control goto send-goal)
