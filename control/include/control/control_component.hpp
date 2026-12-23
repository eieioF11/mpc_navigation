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
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/point_cloud_conversion.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
// mpc_msgs
#include <mpc_msgs/msg/control_command.hpp>
#include <mpc_msgs/msg/control_params.hpp>
#include <mpc_msgs/msg/twist_multi_array.hpp>
// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX

using namespace std::chrono_literals;
namespace mpc_navigation {
  class Control : public ext_rclcpp::ExtensionNode {
    typedef Eigen::Matrix<double, 3, 1> vec3_t;
    typedef Eigen::Matrix<double, 6, 1> vec6_t;

  public:
    Control(const rclcpp::NodeOptions& options) : Control("", options) {}
    Control(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("control_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      using namespace common_utils;
      RCLCPP_INFO(get_logger(), "start control_node");
      // frame
      MAP_FRAME   = param<std::string>("control.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("control.tf_frame.robot_frame", "base_link");
      // topic name
      std::string ODOM_TOPIC    = param<std::string>("control.topic_name.odom", "/odom");
      std::string CMD_VEL_TOPIC = param<std::string>("control.topic_name.cmd_vel", "/auto/cmd_vel");
      // param
      PLANNING_PERIOD           = param<double>("control.control_period", 0.1);
      USE_3D                    = param<bool>("control.use_3d", false);
      ENABLE_ALTITUDE_CONTROL   = param<bool>("control.enable_altitude_control", false);
      DEFAULT_ALTITUDE          = param<double>("control.default_altitude", 1.2);
      MIN_ALTITUDE              = param<double>("control.min_altitude", 0.4);
      MAX_ALTITUDE              = param<double>("control.max_altitude", 6.0);
      ALTITUDE_KP               = param<double>("control.altitude_kp", 1.4);
      ALTITUDE_KD               = param<double>("control.altitude_kd", 0.35);
      MAX_VZ                    = std::max(0.1, param<double>("control.max_vz", 0.8));
      hover_altitude_           = std::clamp(DEFAULT_ALTITUDE, MIN_ALTITUDE, MAX_ALTITUDE);
      std::string LOG_LEVEL_STR = param<std::string>("control.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("control_node", LOG_LEVEL_STR);
      // 収束判定
      GOAL_POS_RANGE              = param<double>("control.goal.pos_range", 0.01);
      GOAL_ANGLE_RANGE            = unit_cast<unit::angle::rad>(param<double>("control.goal.angle_range", 0.1));
      GOAL_MIN_VEL_RANGE          = param<double>("control.goal.min_vel_range", 0.001);
      GOAL_MIN_ANGULAR_RANGE      = param<double>("control.goal.min_angular_range", 0.001);
      std::vector<double> min_vel = param<std::vector<double>>("control.min_vel", std::vector<double>{-0.3, 0.0, -1.0});
      std::vector<double> max_vel = param<std::vector<double>>("control.max_vel", std::vector<double>{0.3, 0.0, 1.0});
      // publisher
      log_.init_data_logger({"vx", "vy", "w", "u_vx", "u_vy", "u_w", "target_dist", "target_diff_angle", "vel", "angular"});
      set_time_sync("/mpc_nav/control_clock", rclcpp::QoS(10).reliable());
      cmd_vel_pub_      = create_publisher<geometry_msgs::msg::Twist>(CMD_VEL_TOPIC, rclcpp::QoS(10));
      control_time_pub_ = create_publisher<std_msgs::msg::Float32>("control/control_time", rclcpp::QoS(10));
      // subscriber
      odom_sub_    = create_subscription<nav_msgs::msg::Odometry>(ODOM_TOPIC, rclcpp::QoS(10),
                                                                  [&](nav_msgs::msg::Odometry::SharedPtr msg) { odom_vel_ = msg->twist.twist; });
      command_sub_ = create_subscription<mpc_msgs::msg::ControlCommand>("/mpc_nav/control_command", rclcpp::QoS(10).reliable(),
                                                                        [&](mpc_msgs::msg::ControlCommand::SharedPtr msg) { command_ = msg; });
      // timer
      timer_   = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0),
                                       tf2::durationFromSec(1.0))) { // 変換無いよ
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        double current_z      = 0.0;
        if (map_to_base_link) {
          current_z = map_to_base_link.value().transform.translation.z;
        }

        if (!command_) {
          if (ENABLE_ALTITUDE_CONTROL) {
            cmd_vel_pub_->publish(make_hover_twist(current_z, hover_altitude_));
          }
          return;
        }
        if (!command_.value()->control_params.control_enabled) {
          command_ = std::nullopt;
          if (ENABLE_ALTITUDE_CONTROL) {
            cmd_vel_pub_->publish(make_hover_twist(current_z, hover_altitude_));
          } else {
            cmd_vel_pub_->publish(ros2_utils::stop());
          }
          return;
        }
        vec6_t x_t, x_tar;
        vec3_t u_t;
        double x_t_z   = current_z;
        double x_tar_z = command_.value()->control_params.target_pose.position.z;
        if (ENABLE_ALTITUDE_CONTROL) {
          x_tar_z         = std::clamp((std::abs(x_tar_z) > 0.05) ? x_tar_z : DEFAULT_ALTITUDE, MIN_ALTITUDE, MAX_ALTITUDE);
          hover_altitude_ = x_tar_z;
        }
        if (map_to_base_link) {
          auto transform = map_to_base_link.value().transform;
          x_t(0)         = odom_vel_.linear.x;
          x_t(1)         = odom_vel_.linear.y;
          x_t(2)         = odom_vel_.angular.z;
          x_t(3)         = transform.translation.x;
          x_t(4)         = transform.translation.y;
          x_t(5)         = tf2::getYaw(transform.rotation);
          x_t_z          = transform.translation.z;
          log_.set("vx", x_t(0));
          log_.set("vy", x_t(1));
          log_.set("w", x_t(2));
        }
        x_tar(3)  = command_.value()->control_params.target_pose.position.x;
        x_tar(4)  = command_.value()->control_params.target_pose.position.y;
        x_tar(5)  = tf2::getYaw(command_.value()->control_params.target_pose.orientation);
        double dt = command_.value()->control_params.dt;
        // control
        double control_time = (this->get_now() - command_.value()->header.stamp).seconds();
        control_time_pub_->publish(ros2_utils::make_float32(control_time));
        if (control_time < 0) control_time = 0;
        size_t n0     = std::round(control_time / dt);
        size_t u_size = command_.value()->optimal_twists.twists.size();
        if (n0 < u_size) {
          vec3_t v0 = make_vec3_t(command_.value()->optimal_twists.twists.at(n0).twist);
          size_t n1 = n0;
          if (n0 + 1 < u_size) n1 += 1;
          vec3_t v1 = make_vec3_t(command_.value()->optimal_twists.twists.at(n1).twist);
          logger_->debug("n0: {} n1: {}", n0, n1);
          logger_->debug("control_time: {}", control_time);
          logger_->debug("v0: {}", eigen_to_string(v0.transpose()));
          logger_->debug("v1: {}", eigen_to_string(v1.transpose()));
          double t = (control_time - dt * n0);
          u_t      = v0 + ((v1 - v0) / dt) * t; // 線形補間
          log_.set("u_vx", u_t(0));
          log_.set("u_vy", u_t(1));
          log_.set("u_w", u_t(2));
          logger_->debug("t: {}", t);
          logger_->debug("u_t: {}", eigen_to_string(u_t.transpose()));
          logger_->debug("diff_x: {}", eigen_to_string((x_tar - x_t).tail(3).head(2).transpose()));
          const double dx          = x_tar(3) - x_t(3);
          const double dy          = x_tar(4) - x_t(4);
          const double dz          = x_tar_z - x_t_z;
          double target_dist       = USE_3D ? std::sqrt(dx * dx + dy * dy + dz * dz) : std::hypot(dx, dy);
          double target_diff_angle = std::abs(common_utils::normalize_angle(x_tar(5) - x_t(5)));
          double vel               = std::hypot(x_t(0), x_t(1));
          double angular           = std::abs(x_t(2));
          log_.set("target_dist", target_dist);
          log_.set("target_diff_angle", target_diff_angle);
          log_.set("vel", vel);
          log_.set("angular", angular);
          logger_->debug("target_dist: {} target_diff_angle: {}", target_dist, target_diff_angle);
          // ゴール判定
          if (target_dist < GOAL_POS_RANGE) {
            if (target_diff_angle < GOAL_ANGLE_RANGE) {
              if (common_utils::approx_zero(vel, GOAL_MIN_VEL_RANGE) && common_utils::approx_zero(angular, GOAL_MIN_ANGULAR_RANGE)) {
                RCLCPP_INFO(get_logger(), "goal !");
                command_ = std::nullopt;
                end();
                if (ENABLE_ALTITUDE_CONTROL) {
                  cmd_vel_pub_->publish(make_hover_twist(x_t_z, hover_altitude_));
                } else {
                  cmd_vel_pub_->publish(ros2_utils::stop());
                }
                return;
              }
            }
          }
          const double vz = ENABLE_ALTITUDE_CONTROL ? compute_altitude_vz(x_t_z, x_tar_z) : 0.0;
          cmd_vel_pub_->publish(make_twist(u_t, vz));
          log_.publish();
        }
      });
      end_srv_ = this->create_client<std_srvs::srv::Trigger>("/planner/end");
      while (!end_srv_->wait_for_service(1s)) {
        if (!rclcpp::ok()) {
          RCLCPP_ERROR(this->get_logger(), "Client interrupted while waiting for service");
          return;
        }
        RCLCPP_INFO(this->get_logger(), "waiting for service...");
      }
    }

    ~Control() { cmd_vel_pub_->publish(ros2_utils::stop()); }

  private:
    int THREAD_NUM;
    // param
    bool HOLONOMIC;
    bool USE_3D                  = false;
    bool ENABLE_ALTITUDE_CONTROL = false;
    double DEFAULT_ALTITUDE      = 1.2;
    double MIN_ALTITUDE          = 0.4;
    double MAX_ALTITUDE          = 6.0;
    double ALTITUDE_KP           = 1.4;
    double ALTITUDE_KD           = 0.35;
    double MAX_VZ                = 0.8;
    double hover_altitude_       = 1.2;
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD;
    double GOAL_POS_RANGE;
    double GOAL_ANGLE_RANGE;
    double GOAL_MIN_VEL_RANGE;
    double GOAL_MIN_ANGULAR_RANGE;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<mpc_msgs::msg::ControlCommand>::SharedPtr command_sub_;
    // publisher
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr control_time_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    // client
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // vel
    geometry_msgs::msg::Twist odom_vel_;
    // command
    std::optional<mpc_msgs::msg::ControlCommand::SharedPtr> command_;
    // function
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

    void end() {
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }
    double compute_altitude_vz(double current_z, double target_z) const {
      const double err = target_z - current_z;
      return std::clamp(ALTITUDE_KP * err - ALTITUDE_KD * odom_vel_.linear.z, -MAX_VZ, MAX_VZ);
    }

    geometry_msgs::msg::Twist make_hover_twist(double current_z, double target_z) const {
      geometry_msgs::msg::Twist twist;
      twist.linear.z = compute_altitude_vz(current_z, target_z);
      return twist;
    }

    geometry_msgs::msg::Twist make_twist(const vec3_t& v, double vz = 0.0) {
      geometry_msgs::msg::Twist twist;
      twist.linear.x  = v(0);
      twist.linear.y  = v(1);
      twist.linear.z  = vz;
      twist.angular.z = v(2);
      return twist;
    }
    vec3_t make_vec3_t(const geometry_msgs::msg::Twist& twist) {
      vec3_t v;
      v(0) = twist.linear.x;
      v(1) = twist.linear.y;
      v(2) = twist.angular.z;
      return v;
    }
  };
} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::Control)
