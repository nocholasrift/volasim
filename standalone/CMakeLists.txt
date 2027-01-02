# Declared here, not in the top-level CMakeLists, because the tracker is moving out of volasim.
include(FetchContent)
if(EXISTS ${CMAKE_SOURCE_DIR}/../blackbox/CMakeLists.txt)
  FetchContent_Declare(blackbox SOURCE_DIR ${CMAKE_SOURCE_DIR}/../blackbox)
else()
  FetchContent_Declare(
    blackbox
    GIT_REPOSITORY https://github.com/nocholasrift/blackbox.git
    GIT_TAG        fe337059cdcd47381718e663041383e59f0c77a2
  )
endif()
FetchContent_MakeAvailable(blackbox)

# Tracks whatever trajectory a planner sends it.
add_executable(lee-control
  src/lee_control.cpp
)
target_include_directories(lee-control PRIVATE
  include
  ${CMAKE_SOURCE_DIR}/include
)
target_link_libraries(lee-control
  PRIVATE
  vola_controller
  cppzmq-static
  volasim_msgs
  blackbox::blackbox
)
target_compile_features(lee-control PRIVATE cxx_std_17)

# The default planner: a minimum-snap trajectory straight to each goal.
add_executable(goto
  src/goto.cpp
)
target_include_directories(goto PRIVATE
  include
  ${CMAKE_SOURCE_DIR}/include
)
target_link_libraries(goto
  PRIVATE
  vola_controller
  cppzmq-static
  volasim_msgs
  blackbox::blackbox
)
target_compile_features(goto PRIVATE cxx_std_17)

add_executable(send-goal
  src/send_goal.cpp
)
target_include_directories(send-goal PRIVATE
  include
  ${CMAKE_SOURCE_DIR}/include
)
target_link_libraries(send-goal
  PRIVATE
  cppzmq-static
  volasim_msgs
)
target_compile_features(send-goal PRIVATE cxx_std_17)
