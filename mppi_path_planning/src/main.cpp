#include <rclcpp/rclcpp.hpp>
#include "mppi_path_planning/mppi_path_planning_component.hpp"

int main(int argc, char * argv[]){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::MPPIPathPlanning>());
  rclcpp::shutdown();
  return 0;
}