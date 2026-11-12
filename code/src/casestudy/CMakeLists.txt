cmake_minimum_required(VERSION 3.5)
project(casestudy)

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
find_package(simple_timer REQUIRED)
find_package(preempt_executor REQUIRED)
find_package(casestudy_tools REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

function(new_casestudy name)
  add_executable(${name} src/${name}.cpp)
  target_include_directories(${name} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  ament_target_dependencies(${name}
    rclcpp std_msgs simple_timer preempt_executor casestudy_tools)
endfunction()

list(APPEND experiments
  casestudy_mc
  # copy casestudy_mc.cpp, and add it's name here
)

foreach(experiment ${experiments})
  new_casestudy(${experiment})
endforeach()

install(TARGETS ${experiments}
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_package()