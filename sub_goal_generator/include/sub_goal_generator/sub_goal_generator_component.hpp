#pragma once
#include <algorithm>
#include <cctype>
#include <execution>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// Eigen
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ROS
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX

using namespace std::chrono_literals;
namespace mpc_navigation {
  class SubGoalGenerator : public ext_rclcpp::ExtensionNode {

  public:
    SubGoalGenerator(const rclcpp::NodeOptions& options) : SubGoalGenerator("", options) {}
    SubGoalGenerator(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("sub_goal_generator_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      using namespace common_utils;
      RCLCPP_INFO(get_logger(), "start sub_goal_generator_node");
      path_     = std::nullopt;
      target_   = std::nullopt;
      grid_map_ = std::nullopt;
      // frame
      MAP_FRAME   = param<std::string>("sub_goal_generator.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("sub_goal_generator.tf_frame.robot_frame", "base_link");
      // topic name
      std::string GLOBALPATH_TOPIC = param<std::string>("sub_goal_generator.topic_name.path", "global_path_planning/path");
      std::string SUB_GOAL_TOPIC   = param<std::string>("sub_goal_generator.topic_name.sub_goal", "/goal");
      std::string TARGET_TOPIC     = param<std::string>("sub_goal_generator.topic_name.target", "/goal_pose");
      std::string MAP_TOPIC        = param<std::string>("sub_goal_generator.topic_name.map", "/map");
      // param
      PERIOD                    = param<double>("sub_goal_generator.generator_period", 0.1);
      std::string LOG_LEVEL_STR = param<std::string>("sub_goal_generator.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      TARGET_DISTANCE           = param<double>("sub_goal_generator.target_distance", 1.0);
      logger_                   = init_logger("sub_goal_generator_node", LOG_LEVEL_STR);
      // publisher
      set_time_sync("/mpc_nav/control_clock", rclcpp::QoS(10).reliable());
      sub_goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/mpc_nav/sub_goal", rclcpp::QoS(10));
      // subscriber
      global_path_sub_ =
          create_subscription<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::Path::SharedPtr msg) {
            path_ = ros2_utils::make_path(*msg);
            if (path_.value().points.size() <= 2) {
              path_ = std::nullopt;
              RCLCPP_WARN(get_logger(), "Invalid Path");
              return;
            }
          });
      goal_sub_ =
          create_subscription<geometry_msgs::msg::PoseStamped>(TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            target_ = Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, tf2::getYaw(msg->pose.orientation));
          });
      map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          MAP_TOPIC, rclcpp::QoS(10).reliable(),
          [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { grid_map_ = ros2_utils::make_gridmap(*msg); });
      // timer
      timer_ = this->create_wall_timer(1s * PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0),
                                     tf2::durationFromSec(1.0))) { // 変換無いよ
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        if (!target_) return;
        double z = 0.0;
        if (!path_) {
          geometry_msgs::msg::PoseStamped sub_goal;
          sub_goal.header.frame_id = MAP_FRAME;
          sub_goal.header.stamp    = now();
          sub_goal.pose            = ros2_utils::make_geometry_pose(target_.value().x(), target_.value().y(), z, target_.value()(2));
          sub_goal_pub_->publish(sub_goal);
          return;
        }
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (map_to_base_link) {
          Eigen::Vector3d x_t, x_tar;
          auto transform    = map_to_base_link.value().transform;
          x_t.x()           = transform.translation.x;
          x_t.y()           = transform.translation.y;
          z                 = transform.translation.z;
          x_t(2)            = tf2::getYaw(transform.rotation);
          size_t near_index = path_.value().get_nearest_point_index(x_t);
          size_t path_size  = path_.value().points.size();
          for (size_t i = near_index; i < path_size; i++) {
            x_tar = path_.value().points.at(i);
            if ((i + 1) < path_size) {
              Eigen::Vector3d x_tar_next = path_.value().points.at(i + 1);
              Eigen::Vector3d x_tar_diff = x_tar_next - x_tar;
              x_tar(2)                   = std::atan2(x_tar_diff.y(), x_tar_diff.x());
            } else
              x_tar(2) = target_.value()(2);
            if ((x_tar - x_t).head(2).norm() > TARGET_DISTANCE) {
              if (grid_map_) {
                logger_->debug("use grid map");
                if (!grid_map_.value().is_wall(x_tar.head(2)))
                  break;
                else
                  logger_->warn("Target point is wall!");
              } else
                break;
            }
          }
          logger_->debug("near_index: {}, path_size: {}", near_index, path_size);
          logger_->debug("x_tar: {}", eigen_to_string(x_tar.transpose()));
          geometry_msgs::msg::PoseStamped sub_goal;
          sub_goal.header.frame_id = MAP_FRAME;
          sub_goal.header.stamp    = now();
          sub_goal.pose            = ros2_utils::make_geometry_pose(x_tar.x(), x_tar.y(), z, x_tar(2));
          sub_goal_pub_->publish(sub_goal);
        }
      });
      end_srv_ =
          create_service<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req,
                                                                                        const std_srvs::srv::Trigger::Response::SharedPtr res) {
            res->success = true;
            res->message = "planner stop!";
            path_        = std::nullopt;
            target_      = std::nullopt;
            RCLCPP_INFO(get_logger(), "planner end!");
          });
    }

  private:
    int THREAD_NUM;
    // param
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PERIOD;
    double TARGET_DISTANCE;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    // publisher
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_pub_;
    // service
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // path
    std::optional<ext::Pathd> path_;
    std::optional<Eigen::Vector3d> target_;
    std::optional<ext::GridMap> grid_map_;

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

    template <typename Derived>
    static std::string eigen_to_string(const Eigen::EigenBase<Derived>& m) {
      std::ostringstream oss;
      oss << m.derived();
      return oss.str();
    }
  };
} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::SubGoalGenerator)
