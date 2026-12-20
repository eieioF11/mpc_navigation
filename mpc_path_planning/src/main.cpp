#include "mpc_path_planning/mpc_path_planning_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::MPCPathPlanning>());
  rclcpp::shutdown();
  return 0;
}
