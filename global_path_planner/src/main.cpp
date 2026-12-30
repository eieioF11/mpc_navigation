#include "global_path_planner/global_path_planner_component.hpp"
#include <rclcpp/rclcpp.hpp>

/**
 * @brief Entry point for the standalone global path planner ROS 2 node
 * @param argc Number of command-line arguments
 * @param argv Array of command-line argument strings
 * @return Process exit status code (0 on normal shutdown)
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::GlobalPathPlanning>());
  rclcpp::shutdown();
  return 0;
}
