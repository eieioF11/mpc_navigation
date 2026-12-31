cmake_minimum_required(VERSION 3.16)
project(mpc_navigation VERSION 2.0.0 LANGUAGES C CXX)

option(MPC_NAV_BUILD_TESTS "Build standalone C++ unit tests for core (zero ROS required)" ON)
option(MPC_NAV_USE_OPENMP "Enable OpenMP parallelization for core" ON)
option(MPC_NAV_BUILD_ROS2 "Build ROS 2 Web Viewer and install ROS 2 assets (auto-detected if ament_cmake is available)" ON)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(Eigen3 REQUIRED NO_MODULE)
if(MPC_NAV_USE_OPENMP)
  find_package(OpenMP)
endif()

# ============================================================================
# 1. Pure C++17 Core Library (ZERO ROS dependencies)
#    Headers live in: include/mpc_navigation/core/
# ============================================================================
add_library(mpc_navigation_core INTERFACE)
add_library(mpc_navigation::core ALIAS mpc_navigation_core)

target_compile_features(mpc_navigation_core INTERFACE cxx_std_17)
target_include_directories(mpc_navigation_core INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(mpc_navigation_core INTERFACE Eigen3::Eigen)

# Resolve common_utils::common_utils_core (supports ROS 2 colcon, standalone CMake install, or sibling checkout)
set(MPC_NAV_USE_COMMON_UTILS_TARGET FALSE)
if(NOT TARGET common_utils::common_utils_core)
  find_package(common_utils QUIET)
endif()

if(TARGET common_utils::common_utils_core)
  target_link_libraries(mpc_navigation_core INTERFACE common_utils::common_utils_core)
  set(MPC_NAV_USE_COMMON_UTILS_TARGET TRUE)
else()
  set(COMMON_UTILS_INCLUDE_DIR "" CACHE PATH "Path to common_utils/include (for standalone pure-CMake builds)")
  if(NOT COMMON_UTILS_INCLUDE_DIR)
    foreach(_cand
      "${CMAKE_CURRENT_SOURCE_DIR}/../../ros2_common_tools/common_utils/include"
      "${CMAKE_CURRENT_SOURCE_DIR}/../../../ros2_common_tools/common_utils/include"
    )
      if(EXISTS "${_cand}/common_utils/utility/math_utils.hpp")
        get_filename_component(COMMON_UTILS_INCLUDE_DIR "${_cand}" ABSOLUTE)
        break()
      endif()
    endforeach()
  endif()
  if(NOT EXISTS "${COMMON_UTILS_INCLUDE_DIR}/common_utils/utility/math_utils.hpp")
    message(FATAL_ERROR "Could not locate common_utils/utility/math_utils.hpp. Install common_utils or pass -DCOMMON_UTILS_INCLUDE_DIR=<path>.")
  endif()
  target_include_directories(mpc_navigation_core INTERFACE
    $<BUILD_INTERFACE:${COMMON_UTILS_INCLUDE_DIR}>
  )
endif()

if(MPC_NAV_USE_OPENMP AND OpenMP_CXX_FOUND)
  target_link_libraries(mpc_navigation_core INTERFACE OpenMP::OpenMP_CXX)
endif()

if(MPC_NAV_BUILD_TESTS)
  enable_testing()

  set(MPC_NAV_CORE_TESTS
    test_terrain_map_25d
    test_global_planner_core
    test_sub_goal_generator_core
    test_mpc_planner_core
    test_control_core
  )

  foreach(test_name ${MPC_NAV_CORE_TESTS})
    add_executable(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} PRIVATE mpc_navigation::core)
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(${test_name} PRIVATE -O2 -Wall -Wextra -Wpedantic)
    endif()
    add_test(NAME ${test_name} COMMAND ${test_name})
  endforeach()
endif()

# ============================================================================
# 2. Optional ROS 2 Layer (skipped cleanly when building without ROS 2)
# ============================================================================
if(MPC_NAV_BUILD_ROS2)
  find_package(ament_cmake QUIET)
endif()

if(MPC_NAV_BUILD_ROS2 AND ament_cmake_FOUND)
  add_compile_options(-O3)
  if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
  endif()

  find_package(Boost REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(rcl_interfaces REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(std_srvs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(visualization_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(tf2_eigen REQUIRED)
  find_package(tf2_geometry_msgs REQUIRED)
  find_package(mpc_msgs REQUIRED)
  find_package(common_utils REQUIRED)
  find_package(extension_node REQUIRED)

  if(NOT TARGET spdlog::spdlog)
    find_package(spdlog REQUIRED)
  endif()

  # Web Viewer component & executable (internal to this package; NOT exported to downstream core consumers)
  add_library(mpc_web_viewer_component SHARED
    src/web_viewer_main.cpp
  )
  target_include_directories(mpc_web_viewer_component PRIVATE
    include
    ${Boost_INCLUDE_DIRS}
  )
  target_link_libraries(mpc_web_viewer_component
    mpc_navigation::core
    pthread
    spdlog::spdlog
  )
  ament_target_dependencies(mpc_web_viewer_component
    rclcpp
    rclcpp_components
    ament_index_cpp
    rcl_interfaces
    std_msgs
    std_srvs
    geometry_msgs
    nav_msgs
    sensor_msgs
    visualization_msgs
    tf2
    tf2_ros
    tf2_eigen
    tf2_geometry_msgs
    mpc_msgs
    common_utils
    extension_node
  )
  rclcpp_components_register_node(mpc_web_viewer_component
    PLUGIN "mpc_navigation::WebViewer"
    EXECUTABLE web_viewer
  )

  # Install headers (core + ros adapters + viewer)
  install(DIRECTORY include/
    DESTINATION include
  )

  # Export ONLY the lightweight pure-C++ core INTERFACE target for downstream packages
  install(TARGETS mpc_navigation_core
    EXPORT export_mpc_navigation_core
  )
  ament_export_targets(export_mpc_navigation_core HAS_LIBRARY_TARGET)
  ament_export_dependencies(Eigen3 common_utils)
  if(MPC_NAV_USE_OPENMP AND OpenMP_CXX_FOUND)
    ament_export_dependencies(OpenMP)
  endif()

  # Install Web Viewer plugin library & executable
  install(TARGETS mpc_web_viewer_component
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION bin
  )
  install(TARGETS web_viewer
    DESTINATION lib/${PROJECT_NAME}
  )

  # Install centralized config, launch, web viewer assets, RViz & simulation worlds
  install(
    DIRECTORY config launch rviz web worlds
    DESTINATION share/${PROJECT_NAME}/
  )

  install(
    PROGRAMS
      scripts/sdf_map_cloud_pub.py
      scripts/quadruped_gait_node.py
    DESTINATION lib/${PROJECT_NAME}
  )

  ament_package()
else()
  # Pure standalone CMake install/export (no ROS required)
  include(GNUInstallDirs)
  include(CMakePackageConfigHelpers)

  install(DIRECTORY include/mpc_navigation/core
    DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/mpc_navigation
  )
  install(TARGETS mpc_navigation_core
    EXPORT mpc_navigationCoreTargets
  )
  install(EXPORT mpc_navigationCoreTargets
    FILE mpc_navigationCoreTargets.cmake
    NAMESPACE mpc_navigation::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mpc_navigation
  )
  configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/mpc_navigationConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/mpc_navigationConfig.cmake
    INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mpc_navigation
  )
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/mpc_navigationConfigVersion.cmake
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
  )
  install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/mpc_navigationConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/mpc_navigationConfigVersion.cmake
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/mpc_navigation
  )
endif()
