#include "mpc_navigation/viewer/web_viewer_component.hpp"
#include <rclcpp/rclcpp.hpp>

/**
 * @brief Entry point for the standalone web viewer ROS 2 node
 * @param argc Number of command-line arguments
 * @param argv Array of command-line argument strings
 * @return Process exit status code (0 on normal shutdown)
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::WebViewer>());
  rclcpp::shutdown();
  return 0;
}
