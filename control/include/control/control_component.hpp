#pragma once
#include <algorithm>
#include <cctype>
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
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
// mpc_msgs
#include <mpc_msgs/msg/control_command.hpp>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils (for ros2_utils / data_logger)
#define USE_ROS2
#include "common_utils/common_utils.hpp"
// pure C++ core
#include "mpc_navigation/core/control/control_core.hpp"

using namespace std::chrono_literals;
namespace mpc_navigation {

  /**
   * @brief Thin ROS 2 interface adapter around mpc_nav_core::ControlCore.
   */
  class Control : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct a Control node with the given ROS 2 node options
     * @param options ROS 2 node options for component composition
     */
    Control(const rclcpp::NodeOptions& options) : Control("", options) {}
    /**
     * @brief Construct a Control node with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    Control(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("control_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(get_logger(), "start control_node");
      // frame
      MAP_FRAME    = param<std::string>("control.tf_frame.map_frame", "map");
      ROBOT_FRAME  = param<std::string>("control.tf_frame.robot_frame", "base_link");
      active_frame_ = MAP_FRAME;
      // topic name
      std::string ODOM_TOPIC    = param<std::string>("control.topic_name.odom", "/odom");
      std::string CMD_VEL_TOPIC = param<std::string>("control.topic_name.cmd_vel", "/auto/cmd_vel");
      // param
      PLANNING_PERIOD           = param<double>("control.control_period", 0.1);
      std::string LOG_LEVEL_STR = param<std::string>("control.log_level", "DEBUG");
      logger_                   = init_logger("control_node", LOG_LEVEL_STR);

      mpc_nav_core::ControlConfig cfg;
      cfg.use_3d                  = param<bool>("control.use_3d", false);
      cfg.enable_altitude_control = param<bool>("control.enable_altitude_control", false);
      cfg.default_altitude        = param<double>("control.default_altitude", 1.2);
      cfg.min_altitude            = param<double>("control.min_altitude", 0.4);
      cfg.max_altitude            = param<double>("control.max_altitude", 6.0);
      cfg.altitude_kp             = param<double>("control.altitude_kp", 1.4);
      cfg.altitude_kd             = param<double>("control.altitude_kd", 0.35);
      cfg.max_vz                  = param<double>("control.max_vz", 0.8);
      cfg.goal_pos_range          = param<double>("control.goal.pos_range", 0.01);
      cfg.goal_angle_range_rad    = common_utils::deg_to_rad(param<double>("control.goal.angle_range", 0.1));
      cfg.goal_min_vel_range      = param<double>("control.goal.min_vel_range", 0.001);
      cfg.goal_min_angular_range  = param<double>("control.goal.min_angular_range", 0.001);
      // Preserve parameter declarations for YAML compatibility
      (void)param<std::vector<double>>("control.min_vel", std::vector<double>{-0.3, 0.0, -1.0});
      (void)param<std::vector<double>>("control.max_vel", std::vector<double>{0.3, 0.0, 1.0});
      core_.set_config(cfg);

      // publisher
      log_.init_data_logger({"vx", "vy", "w", "u_vx", "u_vy", "u_w", "target_dist", "target_diff_angle", "vel", "angular"});
      set_time_sync("/mpc_nav/control_clock", rclcpp::QoS(10).reliable());
      cmd_vel_pub_      = create_publisher<geometry_msgs::msg::Twist>(CMD_VEL_TOPIC, rclcpp::QoS(10));
      control_time_pub_ = create_publisher<std_msgs::msg::Float32>("control/control_time", rclcpp::QoS(10));

      // subscriber
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          ODOM_TOPIC, rclcpp::QoS(10), [&](nav_msgs::msg::Odometry::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            odom_vel_ = msg->twist.twist;
          });
      command_sub_ = create_subscription<mpc_msgs::msg::ControlCommand>(
          "/mpc_nav/control_command", rclcpp::QoS(10).reliable(),
          [&](mpc_msgs::msg::ControlCommand::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (!msg->control_params.header.frame_id.empty()) {
              active_frame_ = msg->control_params.header.frame_id;
            } else {
              active_frame_ = MAP_FRAME;
            }
            core_.set_command(from_ros_command(*msg));
          });

      // timer
      timer_ = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        bool should_run = false;
        geometry_msgs::msg::Twist cur_odom;
        std::string cur_frame = MAP_FRAME;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          should_run = core_.has_command() || core_.config().enable_altitude_control;
          cur_odom   = odom_vel_;
          cur_frame  = active_frame_.empty() ? MAP_FRAME : active_frame_;
        }
        if (!should_run) {
          return;
        }
        if (cur_frame != ROBOT_FRAME &&
            !tf_buffer_.canTransform(cur_frame, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(0.0))) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s %s can not Transform", cur_frame.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        mpc_nav_core::RobotState3D robot;
        robot.linear_vel = Eigen::Vector3d(cur_odom.linear.x, cur_odom.linear.y, cur_odom.linear.z);
        robot.yaw_rate   = cur_odom.angular.z;
        if (cur_frame != ROBOT_FRAME) {
          auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, cur_frame);
          if (map_to_base_link) {
            const auto& tf = map_to_base_link.value().transform;
            robot.position = Eigen::Vector3d(tf.translation.x, tf.translation.y, tf.translation.z);
            robot.yaw      = tf2::getYaw(tf.rotation);
          }
        }
        log_.set("vx", robot.linear_vel.x());
        log_.set("vy", robot.linear_vel.y());
        log_.set("w", robot.yaw_rate);

        const double now_sec = this->get_now().seconds();
        bool had_cmd         = false;
        mpc_nav_core::ControlStepResult res;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          had_cmd = core_.has_command();
          res     = core_.step(robot, now_sec);
        }
        if (had_cmd) {
          control_time_pub_->publish(ros2_utils::make_float32(static_cast<float>(res.control_time)));
        }

        if (res.goal_reached) {
          RCLCPP_INFO(get_logger(), "goal !");
          end();
        }
        if (res.has_output) {
          geometry_msgs::msg::Twist tw;
          tw.linear.x  = res.twist(0);
          tw.linear.y  = res.twist(1);
          tw.linear.z  = res.twist(2);
          tw.angular.z = res.twist(3);
          cmd_vel_pub_->publish(tw);

          if (had_cmd && !res.command_cleared) {
            log_.set("u_vx", res.twist(0));
            log_.set("u_vy", res.twist(1));
            log_.set("u_w", res.twist(3));
            log_.set("target_dist", res.target_dist);
            log_.set("target_diff_angle", res.target_diff_angle);
            log_.set("vel", res.speed);
            log_.set("angular", res.angular_speed);
            logger_->debug("target_dist: {} target_diff_angle: {}", res.target_dist, res.target_diff_angle);
            log_.publish();
          }
        }
      });

      end_srv_ = this->create_client<std_srvs::srv::Trigger>("/planner/end");
    }

    /**
     * @brief Destructor that publishes a zero-velocity stop command if the ROS context is still active
     */
    ~Control() {
      if (rclcpp::ok() && cmd_vel_pub_) {
        cmd_vel_pub_->publish(ros2_utils::stop());
      }
    }

  private:
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    std::string active_frame_;
    double PLANNING_PERIOD = 0.1;
    std::mutex state_mutex_;
    mpc_nav_core::ControlCore core_;
    std::shared_ptr<spdlog::logger> logger_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<mpc_msgs::msg::ControlCommand>::SharedPtr command_sub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr control_time_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    geometry_msgs::msg::Twist odom_vel_;

    /**
     * @brief Convert a ROS ControlCommand message into a core ControlHorizon structure
     * @param msg Incoming ROS ControlCommand message
     * @return Converted ControlHorizon structure
     */
    static mpc_nav_core::ControlHorizon from_ros_command(const mpc_msgs::msg::ControlCommand& msg) {
      mpc_nav_core::ControlHorizon h;
      h.enabled   = msg.control_params.control_enabled;
      h.stamp_sec = rclcpp::Time(msg.header.stamp).seconds();
      h.dt        = msg.control_params.dt;
      h.target    = Eigen::Vector4d(msg.control_params.target_pose.position.x, msg.control_params.target_pose.position.y,
                                    msg.control_params.target_pose.position.z, tf2::getYaw(msg.control_params.target_pose.orientation));
      h.twists.reserve(msg.optimal_twists.twists.size());
      for (const auto& ts : msg.optimal_twists.twists) {
        h.twists.emplace_back(ts.twist.linear.x, ts.twist.linear.y, ts.twist.angular.z);
      }
      return h;
    }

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

    /**
     * @brief Asynchronously notify the planner end service that goal execution has completed
     */
    void end() {
      if (!end_srv_ || !end_srv_->service_is_ready()) return;
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }
  };

} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::Control)
