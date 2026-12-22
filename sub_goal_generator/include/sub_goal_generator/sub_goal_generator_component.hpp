#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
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
      std::string SUB_GOAL_TOPIC   = param<std::string>("sub_goal_generator.topic_name.sub_goal", "/mpc_nav/sub_goal");
      std::string TARGET_TOPIC     = param<std::string>("sub_goal_generator.topic_name.target", "/goal_pose");
      std::string MAP_TOPIC        = param<std::string>("sub_goal_generator.topic_name.map", "/map");
      // param
      PERIOD                    = param<double>("sub_goal_generator.generator_period", 0.1);
      USE_3D                    = param<bool>("sub_goal_generator.use_3d", false);
      std::string LOG_LEVEL_STR = param<std::string>("sub_goal_generator.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      TARGET_DISTANCE           = param<double>("sub_goal_generator.target_distance", 1.0);
      logger_                   = init_logger("sub_goal_generator_node", LOG_LEVEL_STR);
      (void)SUB_GOAL_TOPIC;
      // publisher
      set_time_sync("/mpc_nav/control_clock", rclcpp::QoS(10).reliable());
      sub_goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/mpc_nav/sub_goal", rclcpp::QoS(10));
      // subscriber
      global_path_sub_ =
          create_subscription<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::Path::SharedPtr msg) {
            if (msg->poses.size() <= 2) {
              path_ = std::nullopt;
              RCLCPP_WARN(get_logger(), "Invalid Path");
              return;
            }
            std::vector<Eigen::Vector4d> pts;
            pts.reserve(msg->poses.size());
            for (const auto& ps : msg->poses) {
              pts.emplace_back(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z, tf2::getYaw(ps.pose.orientation));
            }
            path_ = std::move(pts);
          });
      goal_sub_ =
          create_subscription<geometry_msgs::msg::PoseStamped>(TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            target_ = Eigen::Vector4d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf2::getYaw(msg->pose.orientation));
          });
      map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          MAP_TOPIC, rclcpp::QoS(10).reliable(),
          [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { grid_map_ = ros2_utils::make_gridmap(*msg); });
      // timer
      timer_ = this->create_wall_timer(1s * PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(1.0))) {
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        if (!target_) return;
        double robot_z = 0.0;
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (!map_to_base_link) return;

        auto transform = map_to_base_link.value().transform;
        Eigen::Vector3d robot_pos(transform.translation.x, transform.translation.y, transform.translation.z);
        robot_z = transform.translation.z;

        if (!path_ || path_.value().empty()) {
          geometry_msgs::msg::PoseStamped sub_goal;
          sub_goal.header.frame_id = MAP_FRAME;
          sub_goal.header.stamp    = now();
          const double z_out       = USE_3D ? target_.value()(2) : robot_z;
          sub_goal.pose            = ros2_utils::make_geometry_pose(target_.value()(0), target_.value()(1), z_out, target_.value()(3));
          sub_goal_pub_->publish(sub_goal);
          return;
        }

        const auto& pts  = path_.value();
        size_t path_size = pts.size();

        // 最近傍点探索（use_3d=true 時は 3D 距離で探索し、立体交差・複数階層での飛びを防止）
        size_t near_index = 0;
        double min_dist   = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < path_size; ++i) {
          const double d = USE_3D ? (pts[i].head<3>() - robot_pos).norm() : (pts[i].head<2>() - robot_pos.head<2>()).norm();
          if (d < min_dist) {
            min_dist   = d;
            near_index = i;
          }
        }

        Eigen::Vector4d x_tar = pts[near_index];
        for (size_t i = near_index; i < path_size; ++i) {
          x_tar = pts[i];
          if ((i + 1) < path_size) {
            const Eigen::Vector2d diff_xy = pts[i + 1].head<2>() - x_tar.head<2>();
            if (diff_xy.norm() > 1e-6) {
              x_tar(3) = std::atan2(diff_xy.y(), diff_xy.x());
            }
          } else {
            x_tar(3) = target_.value()(3);
          }

          const double dist = USE_3D ? (x_tar.head<3>() - robot_pos).norm() : (x_tar.head<2>() - robot_pos.head<2>()).norm();
          if (dist > TARGET_DISTANCE) {
            if (grid_map_) {
              logger_->debug("use grid map");
              const Eigen::Vector2d gpos = grid_map_.value().get_grid_pos(x_tar.x(), x_tar.y());
              const bool in_b = (0 <= gpos.x() && gpos.x() < static_cast<double>(grid_map_.value().col()) &&
                                 0 <= gpos.y() && gpos.y() < static_cast<double>(grid_map_.value().row()));
              if (!in_b || (!grid_map_.value().is_wall(gpos) && grid_map_.value().at(gpos) < 85))
                break;
              else
                logger_->warn("Target point is wall/obstacle!");
            } else {
              break;
            }
          }
        }

        logger_->debug("near_index: {}, path_size: {}", near_index, path_size);
        logger_->debug("x_tar: {}", eigen_to_string(x_tar.transpose()));
        geometry_msgs::msg::PoseStamped sub_goal;
        sub_goal.header.frame_id = MAP_FRAME;
        sub_goal.header.stamp    = now();
        const double z_out       = USE_3D ? x_tar(2) : robot_z;
        sub_goal.pose            = ros2_utils::make_geometry_pose(x_tar(0), x_tar(1), z_out, x_tar(3));
        sub_goal_pub_->publish(sub_goal);
      });

      end_srv_ =
          create_service<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req,
                                                                                        const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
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
    bool USE_3D = false;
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
    // path ([x, y, z, yaw])
    std::optional<std::vector<Eigen::Vector4d>> path_;
    std::optional<Eigen::Vector4d> target_;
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
