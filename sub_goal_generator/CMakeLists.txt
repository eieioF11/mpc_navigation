cmake_minimum_required(VERSION 3.8)
project(sub_goal_generator)

add_compile_options(-O3)
add_compile_options(-pg)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP)
if (OPENMP_FOUND)
    set (CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
    set (CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
endif()
if(NOT TARGET spdlog::spdlog)
  find_package(spdlog REQUIRED)
endif()
ament_auto_find_build_dependencies()

# create component
ament_auto_add_library(${PROJECT_NAME}_component SHARED
  src/main.cpp
)
target_include_directories(${PROJECT_NAME}_component PRIVATE include)

rclcpp_components_register_node(${PROJECT_NAME}_component
  PLUGIN      "mpc_navigation::SubGoalGenerator"
  EXECUTABLE  ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_component
  tbb
  spdlog::spdlog
)

# install config
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

# build testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()

