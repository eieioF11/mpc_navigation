#include "control/control_component.hpp"
#include <rclcpp/rclcpp.hpp>

/**
 * @brief Entry point for the standalone control ROS 2 node
 * @param argc Number of command-line arguments
 * @param argv Array of command-line argument strings
 * @return Process exit status code (0 on normal shutdown)
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::Control>());
  rclcpp::shutdown();
  return 0;
}