cmake_minimum_required(VERSION 3.10)
project(depth_cluster_ros VERSION 2.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

option(BUILD_TESTING "Build unit tests" ON)
option(BUILD_BENCHMARKS "Build standalone performance benchmarks" ON)
set(BUILD_ROS "AUTO" CACHE STRING "Build ROS1 wrapper (AUTO, ON, OFF)")
set_property(CACHE BUILD_ROS PROPERTY STRINGS AUTO ON OFF)

# ---------------------------------------------------------------------------
# Ultra-lightweight pure C++17 core library (zero external dependencies)
# ---------------------------------------------------------------------------
add_library(depth_clustering_core STATIC
  src/core/range_image.cpp
  src/core/ground_remover.cpp
  src/core/depth_clusterer.cpp
)
add_library(depth_clustering::core ALIAS depth_clustering_core)

target_include_directories(depth_clustering_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_compile_options(depth_clustering_core PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>
  $<$<CXX_COMPILER_ID:MSVC>:/W4>
)

# ---------------------------------------------------------------------------
# Optional thin ROS1 wrapper (auto-detected via catkin, zero PCL dependency)
# ---------------------------------------------------------------------------
set(_build_ros_node FALSE)
if(BUILD_ROS STREQUAL "ON")
  find_package(catkin REQUIRED COMPONENTS roscpp sensor_msgs std_msgs)
  set(_build_ros_node TRUE)
elseif(BUILD_ROS STREQUAL "AUTO")
  find_package(catkin QUIET COMPONENTS roscpp sensor_msgs std_msgs)
  if(catkin_FOUND)
    set(_build_ros_node TRUE)
  else()
    message(STATUS "catkin not found -> building standalone C++17 core without ROS1 wrapper.")
  endif()
endif()

if(_build_ros_node)
  catkin_package(
    INCLUDE_DIRS include
    LIBRARIES depth_clustering_core
    CATKIN_DEPENDS roscpp sensor_msgs std_msgs
  )

  add_executable(depth_cluster_node src/ros/depth_cluster_node.cpp)
  target_include_directories(depth_cluster_node PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(depth_cluster_node PRIVATE depth_clustering_core ${catkin_LIBRARIES})
  target_compile_options(depth_cluster_node PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>
  )
endif()

# ---------------------------------------------------------------------------
# Standalone Unit Tests (CTest)
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  enable_testing()
  add_executable(depth_clustering_tests tests/test_depth_clustering.cpp)
  target_link_libraries(depth_clustering_tests PRIVATE depth_clustering_core)
  target_compile_options(depth_clustering_tests PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>
  )
  add_test(NAME depth_clustering_unit_tests COMMAND depth_clustering_tests)
endif()

# ---------------------------------------------------------------------------
# Standalone Benchmark & Demo Exporter
# ---------------------------------------------------------------------------
if(BUILD_BENCHMARKS)
  add_executable(depth_clustering_bench bench/benchmark.cpp)
  target_link_libraries(depth_clustering_bench PRIVATE depth_clustering_core)
  target_compile_options(depth_clustering_bench PRIVATE
    $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-Wall -Wextra -Wpedantic>
  )
endif()
