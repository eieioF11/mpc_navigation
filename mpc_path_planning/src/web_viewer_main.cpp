#include "mpc_path_planning/viewer/web_viewer_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::WebViewer>());
  rclcpp::shutdown();
  return 0;
}
