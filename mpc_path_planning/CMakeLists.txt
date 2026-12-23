cmake_minimum_required(VERSION 3.8)
project(mpc_path_planning)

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
find_package(Boost REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP)

if(OPENMP_FOUND)
  set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} ${OpenMP_C_FLAGS}")
  set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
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
  PLUGIN "mpc_navigation::MPCPathPlanning"
  EXECUTABLE ${PROJECT_NAME}
)
target_link_libraries(${PROJECT_NAME}_component
  tbb
  spdlog::spdlog
)

# web viewer component & executable (distinct library name to avoid collision with simple_slam's libweb_viewer_component.so)
ament_auto_add_library(mpc_web_viewer_component SHARED
  src/web_viewer_main.cpp
)
target_include_directories(mpc_web_viewer_component PRIVATE
  include
  ${Boost_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)
rclcpp_components_register_node(mpc_web_viewer_component
  PLUGIN "mpc_navigation::WebViewer"
  EXECUTABLE web_viewer
)
target_link_libraries(mpc_web_viewer_component
  pthread
  spdlog::spdlog
)

# install config, web assets & simulation worlds
install(
  DIRECTORY launch config rviz web worlds
  DESTINATION share/${PROJECT_NAME}/
)

install(
  PROGRAMS
    scripts/sdf_map_cloud_pub.py
    scripts/quadruped_gait_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# build testing
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package()
