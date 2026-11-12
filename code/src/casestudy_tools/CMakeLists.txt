cmake_minimum_required(VERSION 3.5)
project(casestudy_tools)

if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(preempt_executor REQUIRED)
find_package(simple_timer REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

add_library(opensimplex lib/OpenSimplexNoise/OpenSimplexNoise/OpenSimplexNoise.cpp)
target_include_directories(opensimplex PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lib/OpenSimplexNoise>
  $<INSTALL_INTERFACE:include>)

add_library(primes_workload src/primes_workload.cpp)
target_include_directories(primes_workload PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(primes_workload simple_timer rclcpp preempt_executor)

add_library(node_runtime_params src/node_runtime_params.cpp)
target_include_directories(node_runtime_params PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(node_runtime_params opensimplex)

add_library(test_nodes src/test_nodes.cpp)
target_include_directories(test_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(test_nodes primes_workload node_runtime_params)
ament_target_dependencies(test_nodes rclcpp std_msgs simple_timer)

add_library(experiment_host src/experiment.cpp)
target_include_directories(experiment_host PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(experiment_host primes_workload test_nodes node_runtime_params)
ament_target_dependencies(experiment_host rclcpp std_msgs simple_timer preempt_executor)

install(
  DIRECTORY include/
  DESTINATION include
)

install(FILES
  lib/OpenSimplexNoise/OpenSimplexNoise/OpenSimplexNoise.h
  DESTINATION include/OpenSimplexNoise
)

install(
  TARGETS opensimplex primes_workload node_runtime_params test_nodes experiment_host
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

ament_export_include_directories(include)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp std_msgs simple_timer preempt_executor)
ament_package()