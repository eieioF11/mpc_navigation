#pragma once
#include <algorithm>
#include <cctype>
#include <execution>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ros2
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"
// OpenMP
#include <omp.h>
// planner
#include "planner/a_star.hpp"
#include "planner/dijkstra.hpp"
#include "planner/extension_a_star.hpp"
#include "planner/grid_path_planner.hpp"
#include "planner/wave_propagation.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX
//******************************************************************************
// デバック関連設定
#define DEBUG_OUTPUT
//******************************************************************************
using namespace std::chrono_literals;
namespace mpc_navigation {

  class GlobalPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    GlobalPathPlanning(const rclcpp::NodeOptions& options) : GlobalPathPlanning("", options) {}
    GlobalPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("global_path_planning_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(this->get_logger(), "start global_path_planning_node");
      end_ = std::nullopt;
      // get param
      std::string MAP_TOPIC        = param<std::string>("global_path_planning.topic_name.map", "/map");
      std::string GLOBALPATH_TOPIC = param<std::string>("global_path_planning.topic_name.global_path", "global_path_planning/path");
      std::string TARGET_TOPIC     = param<std::string>("global_path_planning.topic_name.target", "/goal_pose");
      std::string RESET_SRV        = param<std::string>("global_path_planning.service_name.reset", "/global_path_planning/reset");
      // frame
      MAP_FRAME   = param<std::string>("global_path_planning.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("global_path_planning.tf_frame.robot_frame", "base_link");
      // setup
      PLANNING_PERIOD           = param<double>("global_path_planning.planning_period", 0.1);
      std::string PATH_PLANNER  = param<std::string>("global_path_planning.path_planner", "a_star");
      double w                  = param<double>("global_path_planning.extension_a_star.weight", 0.04);
      std::string LOG_LEVEL_STR = param<std::string>("global_path_planning.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("global_path_planning_node", LOG_LEVEL_STR);
      // グリッドパスプランニング設定
      if (PATH_PLANNER.compare("wave_propagation") == 0)
        planner_ = std::make_shared<planner::WavePropagation>();
      else if (PATH_PLANNER.compare("wave_propagation_dist_map") == 0)
        planner_ = std::make_shared<planner::WavePropagation>(true);
      else if (PATH_PLANNER.compare("a_star") == 0)
        planner_ = std::make_shared<planner::AStar>();
      else if (PATH_PLANNER.compare("extension_a_star") == 0)
        planner_ = std::make_shared<planner::ExtensionAStar>(w);
      else if (PATH_PLANNER.compare("dijkstra") == 0)
        planner_ = std::make_shared<planner::Dijkstra>();
      else if (PATH_PLANNER.compare("dijkstra_dist_map") == 0)
        planner_ = std::make_shared<planner::Dijkstra>(true);
      else {
        RCLCPP_ERROR(get_logger(), "Nonexistent path planner algorithm");
        return;
      }
      RCLCPP_INFO(get_logger(), "path planner: %s", PATH_PLANNER.c_str());
      planner_->set_log_level(logger_->level());
      planner_->set_timer([&]() { return now().seconds(); });
      planner_->set_time_out(param<double>("global_path_planning.time_out", 2.0));
      // init
      // publisher
      path_pub_      = this->create_publisher<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable());
      calc_time_pub_ = create_publisher<std_msgs::msg::Float32>("global_path_planning/calc_time", rclcpp::QoS(10));
      // subscriber
      goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) { end_ = pose_to_vector2d(msg->pose); });
      map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          MAP_TOPIC, rclcpp::QoS(10).reliable(),
          [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { planner_->set_map(ros2_utils::make_gridmap(*msg)); });
      timer_     = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0),
                                         tf2::durationFromSec(1.0))) { // 変換無いよ
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        Eigen::Vector2d start;
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (map_to_base_link) {
          auto transform = map_to_base_link.value().transform;
          start.x()      = transform.translation.x;
          start.y()      = transform.translation.y;
        }
        if (!end_) {
          return;
        }
        std::vector<Eigen::Vector2d> path = planner_->planning(start, end_.value());
        path_pub_->publish(make_path(path));
      });
      reset_srv_ = create_service<std_srvs::srv::SetBool>(
          RESET_SRV, [&](const std_srvs::srv::SetBool::Request::SharedPtr req, const std_srvs::srv::SetBool::Response::SharedPtr res) {
            res->success = true;
            res->message = req->data ? "planner reset!" : " ";
            if (req->data) {
              end_ = std::nullopt;
              RCLCPP_INFO(get_logger(), "planner reset!");
            }
          });
      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/mpc_nav/global_path_planning/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            res->success = true;
            res->message = "global_path_planning stop!";
            end_ = std::nullopt;
            RCLCPP_INFO(get_logger(), "global_path_planning end!");
          });
    }

  private:
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    // publisher
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr calc_time_pub_;
    // service
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // planner
    std::shared_ptr<planner::GridPathPlanner> planner_;

    std::optional<Eigen::Vector2d> end_;

    static spdlog::level::level_enum parse_log_level(std::string level_str) {
      std::transform(level_str.begin(), level_str.end(), level_str.begin(),
                     [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
      if (level_str == "TRACE") return spdlog::level::trace;
      if (level_str == "DEBUG") return spdlog::level::debug;
      if (level_str == "INFO") return spdlog::level::info;
      if (level_str == "WARN" || level_str == "WARNING") return spdlog::level::warn;
      if (level_str == "ERROR" || level_str == "ERR") return spdlog::level::err;
      if (level_str == "CRITICAL") return spdlog::level::critical;
      if (level_str == "NONE" || level_str == "OFF") return spdlog::level::off;
      return spdlog::level::info;
    }

    static std::shared_ptr<spdlog::logger> init_logger(const std::string& name, const std::string& level_str) {
      auto logger = spdlog::get(name);
      if (!logger) {
        logger = spdlog::stdout_color_mt(name);
      }
      const auto level = parse_log_level(level_str);
      logger->set_level(level);
      spdlog::set_level(level);
      return logger;
    }

    Eigen::Vector2d pose_to_vector2d(const geometry_msgs::msg::Pose& pose) {
      Eigen::Vector2d v;
      v.x() = pose.position.x;
      v.y() = pose.position.y;
      return v;
    }

    nav_msgs::msg::Path make_path(const std::vector<Eigen::Vector2d>& path) {
      nav_msgs::msg::Path path_msg;
      path_msg.header = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
      for (const Eigen::Vector2d& p : path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header          = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
        pose.pose.position.x = p.x();
        pose.pose.position.y = p.y();
        pose.pose.position.z = 0.0;
        path_msg.poses.push_back(pose);
      }
      return path_msg;
    }
  };

} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::GlobalPathPlanning)
