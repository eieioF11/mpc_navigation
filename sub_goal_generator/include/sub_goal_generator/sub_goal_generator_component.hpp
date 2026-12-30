#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>
// Eigen
#include <Eigen/Dense>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ROS
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils (for ros2_utils)
#define USE_ROS2
#include "common_utils/common_utils.hpp"
// pure C++ core + ROS adapters
#include "mpc_navigation/core/sub_goal/sub_goal_generator_core.hpp"
#include "mpc_navigation/ros/terrain_ros_adapter.hpp"

using namespace std::chrono_literals;
namespace mpc_navigation {

  /**
   * @brief Thin ROS 2 interface adapter around mpc_nav_core::SubGoalGeneratorCore.
   */
  class SubGoalGenerator : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct a SubGoalGenerator node with the given ROS 2 node options
     * @param options ROS 2 node options for component composition
     */
    SubGoalGenerator(const rclcpp::NodeOptions& options) : SubGoalGenerator("", options) {}
    /**
     * @brief Construct a SubGoalGenerator node with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    SubGoalGenerator(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("sub_goal_generator_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(get_logger(), "start sub_goal_generator_node");
      // frame
      MAP_FRAME   = param<std::string>("sub_goal_generator.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("sub_goal_generator.tf_frame.robot_frame", "base_link");
      // topic name
      std::string GLOBALPATH_TOPIC = param<std::string>("sub_goal_generator.topic_name.path", "global_path_planning/path");
      std::string SUB_GOAL_TOPIC   = param<std::string>("sub_goal_generator.topic_name.sub_goal", "/mpc_nav/sub_goal");
      std::string TARGET_TOPIC     = param<std::string>("sub_goal_generator.topic_name.target", "/goal_pose");
      std::string MAP_TOPIC        = param<std::string>("sub_goal_generator.topic_name.map", "/map");
      if (SUB_GOAL_TOPIC.empty()) SUB_GOAL_TOPIC = "/mpc_nav/sub_goal";
      // param
      PERIOD                    = param<double>("sub_goal_generator.generator_period", 0.05);
      std::string LOG_LEVEL_STR = param<std::string>("sub_goal_generator.log_level", "DEBUG");
      logger_                   = init_logger("sub_goal_generator_node", LOG_LEVEL_STR);

      mpc_nav_core::SubGoalConfig cfg;
      cfg.use_3d                 = param<bool>("sub_goal_generator.use_3d", false);
      cfg.target_distance        = param<double>("sub_goal_generator.target_distance", 1.2);
      cfg.smoothing_tau          = param<double>("sub_goal_generator.smoothing_time_constant", 0.20);
      cfg.adaptive_enable        = param<bool>("sub_goal_generator.adaptive.enable", true);
      cfg.min_target_distance    = param<double>("sub_goal_generator.adaptive.min_distance", 0.6);
      cfg.max_target_distance    = param<double>("sub_goal_generator.adaptive.max_distance", 1.8);
      cfg.curvature_gain         = param<double>("sub_goal_generator.adaptive.curvature_gain", 1.5);
      cfg.curvature_lookahead    = param<double>("sub_goal_generator.adaptive.curvature_lookahead", 2.0);
      cfg.curvature_sample_step  = param<double>("sub_goal_generator.adaptive.curvature_sample_step", 0.30);
      cfg.distance_smoothing_tau = param<double>("sub_goal_generator.adaptive.distance_smoothing_tau", 0.30);
      core_.set_config(cfg);

      const auto& c = core_.config();
      RCLCPP_INFO(get_logger(),
                  "target_distance=%.2f m, adaptive=%s (range=[%.2f, %.2f] m, curv_gain=%.2f, curv_lookahead=%.2f m, step=%.2f m)",
                  c.target_distance, c.adaptive_enable ? "true" : "false", c.min_target_distance, c.max_target_distance, c.curvature_gain,
                  c.curvature_lookahead, c.curvature_sample_step);

      // publisher
      set_time_sync("/mpc_nav/control_clock", rclcpp::QoS(10).reliable());
      sub_goal_pub_    = create_publisher<geometry_msgs::msg::PoseStamped>(SUB_GOAL_TOPIC, rclcpp::QoS(10));
      target_dist_pub_ = create_publisher<std_msgs::msg::Float32>("/mpc_nav/sub_goal_distance", rclcpp::QoS(10));

      // dynamic parameter callback
      param_cb_handle_ = this->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        std::lock_guard<std::mutex> lock(core_mutex_);
        auto next = core_.config();

        auto get_numeric = [](const rclcpp::Parameter& p, double& out) -> bool {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            out = p.as_double();
            return std::isfinite(out);
          }
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            out = static_cast<double>(p.as_int());
            return true;
          }
          return false;
        };

        for (const auto& p : params) {
          const std::string& name = p.get_name();
          double val              = 0.0;
          if (name == "sub_goal_generator.target_distance") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.target_distance must be > 0";
              return result;
            }
            next.target_distance = val;
          } else if (name == "sub_goal_generator.smoothing_time_constant") {
            if (!get_numeric(p, val) || val < 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.smoothing_time_constant must be >= 0";
              return result;
            }
            next.smoothing_tau = val;
          } else if (name == "sub_goal_generator.adaptive.enable") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.enable must be bool";
              return result;
            }
            next.adaptive_enable = p.as_bool();
          } else if (name == "sub_goal_generator.adaptive.min_distance") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.min_distance must be > 0";
              return result;
            }
            next.min_target_distance = val;
          } else if (name == "sub_goal_generator.adaptive.max_distance") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.max_distance must be > 0";
              return result;
            }
            next.max_target_distance = val;
          } else if (name == "sub_goal_generator.adaptive.curvature_gain") {
            if (!get_numeric(p, val) || val < 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.curvature_gain must be >= 0";
              return result;
            }
            next.curvature_gain = val;
          } else if (name == "sub_goal_generator.adaptive.curvature_lookahead") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.curvature_lookahead must be > 0";
              return result;
            }
            next.curvature_lookahead = val;
          } else if (name == "sub_goal_generator.adaptive.curvature_sample_step") {
            if (!get_numeric(p, val) || val < 0.05) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.curvature_sample_step must be >= 0.05";
              return result;
            }
            next.curvature_sample_step = val;
          } else if (name == "sub_goal_generator.adaptive.distance_smoothing_tau") {
            if (!get_numeric(p, val) || val < 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.distance_smoothing_tau must be >= 0";
              return result;
            }
            next.distance_smoothing_tau = val;
          }
        }

        if (next.min_target_distance > next.max_target_distance) {
          result.successful = false;
          result.reason     = "sub_goal_generator.adaptive.min_distance must be <= max_distance";
          return result;
        }

        core_.set_config(next);
        RCLCPP_INFO(get_logger(),
                    "Updated sub_goal_generator params: target_distance=%.2f, adaptive=%s [%.2f, %.2f], curv_gain=%.2f, lookahead=%.2f",
                    next.target_distance, next.adaptive_enable ? "true" : "false", next.min_target_distance, next.max_target_distance,
                    next.curvature_gain, next.curvature_lookahead);
        return result;
      });

      // subscriber
      global_path_sub_ =
          create_subscription<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::Path::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(core_mutex_);
            if (msg->poses.size() <= 2) {
              core_.clear_path();
              RCLCPP_WARN(get_logger(), "Invalid Path");
              return;
            }
            std::vector<Eigen::Vector4d> pts;
            pts.reserve(msg->poses.size());
            for (const auto& ps : msg->poses) {
              pts.emplace_back(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z, tf2::getYaw(ps.pose.orientation));
            }
            core_.set_path(std::move(pts));
          });
      goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_.set_target(
                Eigen::Vector4d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf2::getYaw(msg->pose.orientation)));
          });
      {
        rclcpp::SubscriptionOptions map_sub_opts;
        map_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        map_sub_                            = create_subscription<nav_msgs::msg::OccupancyGrid>(
            MAP_TOPIC, rclcpp::QoS(1).transient_local().reliable(),
            [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
              std::lock_guard<std::mutex> lock(core_mutex_);
              core_.set_grid_map(mpc_terrain::from_occupancy_grid(*msg));
            },
            map_sub_opts);
      }

      // timer
      timer_ = this->create_wall_timer(1s * PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(0.0))) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (!map_to_base_link) return;
        const auto& tf = map_to_base_link.value().transform;
        const Eigen::Vector3d robot_pos(tf.translation.x, tf.translation.y, tf.translation.z);

        mpc_nav_core::SubGoalOutput out;
        {
          std::lock_guard<std::mutex> lock(core_mutex_);
          if (!core_.has_target()) return;
          out = core_.compute(robot_pos, PERIOD);
        }
        if (!out.valid) return;

        if (out.skipped_obstacle_cell) {
          logger_->warn("Target point is wall/obstacle!");
        }
        if (!out.direct_target_fallback) {
          logger_->debug("near_index: {}, curv: {:.3f}, lookahead: {:.2f} m", out.near_index, out.effective_curvature, out.effective_distance);
        }

        geometry_msgs::msg::PoseStamped sub_goal;
        sub_goal.header.frame_id = MAP_FRAME;
        sub_goal.header.stamp    = now();
        sub_goal.pose            = ros2_utils::make_geometry_pose(out.pose(0), out.pose(1), out.pose(2), out.pose(3));
        sub_goal_pub_->publish(sub_goal);
        if (target_dist_pub_) {
          target_dist_pub_->publish(ros2_utils::make_float32(static_cast<float>(out.effective_distance)));
        }
      });

      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/mpc_nav/sub_goal_generator/end",
          [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
            res->success = true;
            res->message = "planner stop!";
            {
              std::lock_guard<std::mutex> lock(core_mutex_);
              core_.reset();
            }
            RCLCPP_INFO(get_logger(), "planner end!");
          });
    }

  private:
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PERIOD = 0.05;
    std::mutex core_mutex_;
    mpc_nav_core::SubGoalGeneratorCore core_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    std::shared_ptr<spdlog::logger> logger_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr target_dist_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;

    /**
     * @brief Parse a log level name string into a spdlog level enumeration
     * @param level_str Case-insensitive log level name (e.g., DEBUG, INFO, WARN)
     * @return Corresponding spdlog log level, defaulting to spdlog::level::info
     */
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

    /**
     * @brief Retrieve or create a named spdlog console logger and set its verbosity level
     * @param name Logger identifier
     * @param level_str Desired log level name string
     * @return Shared pointer to the configured spdlog logger
     */
    static std::shared_ptr<spdlog::logger> init_logger(const std::string& name, const std::string& level_str) {
      auto logger = spdlog::get(name);
      if (!logger) {
        logger = spdlog::stdout_color_mt(name);
      }
      const auto level = parse_log_level(level_str);
      logger->set_level(level);
      return logger;
    }
  };

} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::SubGoalGenerator)
