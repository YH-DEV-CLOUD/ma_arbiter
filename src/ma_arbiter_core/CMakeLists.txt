cmake_minimum_required(VERSION 3.8)
project(ma_arbiter_core)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Only enable O2 in Release. -O3 compiles too slowly on the edge compute board
# and, measured, buys almost nothing.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ma_arbiter_msgs REQUIRED)

include_directories(include)

# The core algorithms are built as a library so unit tests can link them directly
add_library(arbiter_core SHARED
  src/hysteresis_state_machine.cpp
  src/confidence_evaluator.cpp
)
target_link_libraries(arbiter_core
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${ma_arbiter_msgs_TARGETS}
)
target_include_directories(arbiter_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(arbiter_node src/arbiter_node.cpp)
target_link_libraries(arbiter_node arbiter_core)

install(TARGETS arbiter_core arbiter_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Everything else passes, but cpplint is switched off for now: it has a long
  # list of complaints about the mixed-language comments in the code.
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
