#include <rclcpp/rclcpp.hpp>
#include "cost_map/cost_map_component.hpp"

int main(int argc, char * argv[]){
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mpc_navigation::CostMap>());
  rclcpp::shutdown();
  return 0;
}