#include <rclcpp/rclcpp.hpp>
#include "global_path_planning/global_path_planning_component.hpp"

int main(int argc, char * argv[]){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::GlobalPathPlanning>());
  rclcpp::shutdown();
  return 0;
}