#include "sub_goal_generator/sub_goal_generator_component.hpp"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::SubGoalGenerator>());
  rclcpp::shutdown();
  return 0;
}