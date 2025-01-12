#pragma once
#include <execution>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <queue>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// Eigen
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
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
// planner
#include "mppi/mppi.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX

using namespace std::chrono_literals;
namespace mpc_navigation {
  constexpr size_t DIM_U = 3;
  constexpr size_t DIM_X = 6;
  typedef Eigen::Matrix<double, DIM_U, 1> control_t; // [vx, vy, w]T
  typedef Eigen::Matrix<double, DIM_X, 1> state_t;   // [vx, vy, w, x, y, theta]T
  const std::unordered_map<std::string, size_t> VECTOR_MAP = {{"vx", 0}, {"vy", 1}, {"w", 2}, {"x", 3}, {"y", 4}, {"yaw", 5}};

  class MPPIPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    MPPIPathPlanning(const rclcpp::NodeOptions& options) : MPPIPathPlanning("", options) {}
    MPPIPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("mppi_path_planning_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      using namespace common_utils;
      RCLCPP_INFO(get_logger(), "start mppi_path_planning_node");
      THREAD_NUM = omp_get_max_threads();
      x_tar_     = std::nullopt;
      // frame
      MAP_FRAME   = param<std::string>("mppi_path_planning.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("mppi_path_planning.tf_frame.robot_frame", "base_link");
      // topic name
      std::string MAP_TOPIC    = param<std::string>("mppi_path_planning.topic_name.map", "/lrf/storage_map");
      std::string TARGET_TOPIC = param<std::string>("mppi_path_planning.topic_name.target", "/goal_pose");
      std::string ODOM_TOPIC   = param<std::string>("mppi_path_planning.topic_name.odom", "/odom");
      // param
      PLANNING_PERIOD           = param<double>("mppi_path_planning.planning_period", 0.1);
      std::string LOG_LEVEL_STR = param<std::string>("mppi_path_planning.log_level", "DEBUG"); // DEBUG, INFO, WARN, ERROR, NONE
      logger_.set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      USE_SUB_GOAL = param<bool>("mppi_path_planning.use_sub_goal", false);
      // mppi
      MPPI::param_t<DIM_U, DIM_X> mppi_param;
      mppi_param.T      = param<int>("mppi_path_planning.mppi.T", 40);
      mppi_param.K      = param<int>("mppi_path_planning.mppi.K", 500);
      mppi_param.J      = param<double>("mppi_path_planning.mppi.J", 0.1);
      mppi_param.dt     = param<double>("mppi_path_planning.mppi.dt", 0.01);
      mppi_param.lambda = param<double>("mppi_path_planning.mppi.lambda", 1.0);
      mppi_param.alpha  = param<double>("mppi_path_planning.mppi.alpha", 0.2);
      Eigen::VectorXd sigma_vec =
          common_utils::set_vectorx<double>(param<std::vector<double>>("mppi_path_planning.mppi.sigma", std::vector<double>{0.5, 0.0001, 2.5}));
      Eigen::VectorXd state_weight_vec = common_utils::set_vectorx<double>(
          param<std::vector<double>>("mppi_path_planning.mppi.weight.state", std::vector<double>{10.0, 0, 1.0, 800.0, 800.0, 0.0}));
      Eigen::VectorXd control_weight_vec =
          common_utils::set_vectorx<double>(param<std::vector<double>>("mppi_path_planning.mppi.weight.control", std::vector<double>{2.0, 0.0, 5.0}));
      Eigen::VectorXd terminal_weight_vec = common_utils::set_vectorx<double>(
          param<std::vector<double>>("mppi_path_planning.mppi.weight.terminal", std::vector<double>{0.0, 0.0, 0.0, 1200.0, 1200.0, 1.0}));
      mppi_param.sigma = sigma_vec.array().matrix().asDiagonal();
      mppi_param.Q     = state_weight_vec.array().matrix().asDiagonal();
      mppi_param.R     = control_weight_vec.array().matrix().asDiagonal();
      mppi_param.Q_T   = terminal_weight_vec.array().matrix().asDiagonal();
      logger_.INFO() << "sigma:\n" << mppi_param.sigma << ext::Logger::endl;
      logger_.INFO() << "Q:\n" << mppi_param.Q << ext::Logger::endl;
      logger_.INFO() << "R:\n" << mppi_param.R << ext::Logger::endl;
      logger_.INFO() << "Q_T:\n" << mppi_param.Q_T << ext::Logger::endl;
      mppi_param.window_size         = param<double>("mppi_path_planning.mppi.window_size", 70.0);
      mppi_param.obstacle_cost       = param<double>("mppi_path_planning.mppi.obstacle_cost", 2000.0);
      mppi_param.terminal_distance   = param<double>("mppi_path_planning.mppi.terminal_distance", 0.1);
      std::vector<double> min_vel    = param<std::vector<double>>("mppi_path_planning.min_vel", std::vector<double>{-0.3, 0.0, -1.0});
      std::vector<double> max_vel    = param<std::vector<double>>("mppi_path_planning.max_vel", std::vector<double>{0.3, 0.0, 1.0});
      mppi_param.use_cost_map        = param<bool>("mppi_path_planning.cost_map", true);
      mppi_param.max_cost_map_value  = param<double>("mppi_path_planning.max_cost_map_value", 0.7);
      mppi_param.min_cost_map_value  = param<double>("mppi_path_planning.min_cost_map_value", 0.5);
      double xy_vel_time_constant    = param<double>("mppi_path_planning.xy_vel_time_constant", 0.0);
      double theta_vel_time_constant = param<double>("mppi_path_planning.theta_vel_time_constant", 0.0);
      mppi_param.angle_normalization = param<bool>("mppi_path_planning.mppi.angle_normalization", true);
      mppi_param.vector_map          = VECTOR_MAP;
      HOLONOMIC                      = param<bool>("mppi_path_planning.holonomic", false);
      mppi_param.holonomic           = HOLONOMIC;
      control_params_.holonomic      = HOLONOMIC;
      lpf_xy_gain_                   = mppi_param.dt / (mppi_param.dt + xy_vel_time_constant);
      lpf_theta_gain_                = mppi_param.dt / (mppi_param.dt + theta_vel_time_constant);
      mppi_                          = std::make_shared<MPPI::MPPIPathPlanner<DIM_U, DIM_X>>(
          mppi_param, std::bind(&MPPIPathPlanning::f, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
      mppi_->set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      mppi_->set_velocity_limit({min_vel[0], min_vel[1], min_vel[2]}, {max_vel[0], max_vel[1], max_vel[2]});
      control_params_.control_enabled = false;
      control_params_.dt              = mppi_param.dt;
      // publisher
      log_.init_data_logger({"vx", "vy", "w", "u_vx", "u_vy", "u_w", "x_t", "y_t", "theta_t", "x_tar", "y_tar", "theta_tar"});
      publish_clock("/mpc_nav/control_clock", 1ms, rclcpp::QoS(10).reliable());
      command_pub_            = create_publisher<mpc_msgs::msg::ControlCommand>("/mpc_nav/control_command", rclcpp::QoS(10).reliable());
      opti_path_pub_          = create_publisher<nav_msgs::msg::Path>("mppi/opti_path", rclcpp::QoS(10).reliable());
      sample_path_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("mppi/sample_path", rclcpp::QoS(10));
      solve_time_pub_         = create_publisher<std_msgs::msg::Float32>("/mpc_nav/solve_time", rclcpp::QoS(10));
      nav_status_pub_         = create_publisher<std_msgs::msg::String>("/mpc_nav/nav_status", rclcpp::QoS(5));
      // subscriber
      map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          MAP_TOPIC, rclcpp::QoS(10).reliable(),
          [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { mppi_->set_map(ros2_utils::make_gridmap(*msg)); });
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(ODOM_TOPIC, rclcpp::QoS(10),
                                                               [&](nav_msgs::msg::Odometry::SharedPtr msg) { odom_vel_ = msg->twist.twist; });
      goal_sub_ =
          create_subscription<geometry_msgs::msg::PoseStamped>(TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            control_params_.target_pose = msg->pose;
            x_tar_                      = pose_to_vec6_t(msg->pose);
            if (x_tar_) {
              log_.set("x_tar", x_tar_.value()(3));
              log_.set("y_tar", x_tar_.value()(4));
              log_.set("theta_tar", x_tar_.value()(5));
            }
          });
      // service
      reset_srv_ = create_service<std_srvs::srv::SetBool>(
          "/planner/reset", [&](const std_srvs::srv::SetBool::Request::SharedPtr req, const std_srvs::srv::SetBool::Response::SharedPtr res) {
            res->success = true;
            res->message = req->data ? "planner reset!" : " ";
            if (req->data) {
              x_tar_ = std::nullopt;
              stop_cmd();
              sub_goal_end();
              RCLCPP_INFO(get_logger(), "planner reset!");
              nav_status_pub_->publish(ros2_utils::make_string("reset"));
            }
          });
      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/planner/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            res->success = true;
            res->message = "planner stop!";
            x_tar_       = std::nullopt;
            stop_cmd();
            sub_goal_end();
            RCLCPP_INFO(get_logger(), "planner end!");
            nav_status_pub_->publish(ros2_utils::make_string("end"));
          });
      // timer
      timer_ = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0),
                                     tf2::durationFromSec(1.0))) { // 変換無いよ
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          stop_cmd();
          return;
        }
        control_params_.control_enabled = false;
        auto map_to_base_link           = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (map_to_base_link) {
          auto transform = map_to_base_link.value().transform;
          x_t_(0)        = odom_vel_.linear.x;
          x_t_(1)        = odom_vel_.linear.y;
          x_t_(2)        = odom_vel_.angular.z;
          x_t_(3)        = transform.translation.x;
          x_t_(4)        = transform.translation.y;
          x_t_(5)        = tf2::getYaw(transform.rotation);
          // log設定
          log_.set("vx", x_t_(0));
          log_.set("vy", x_t_(1));
          log_.set("w", x_t_(2));
          log_.set("x_t", x_t_(3));
          log_.set("y_t", x_t_(4));
          log_.set("theta_t", x_t_(5));
        }
        if (!x_tar_) {
          nav_status_pub_->publish(ros2_utils::make_string("standby"));
          return;
        }
        nav_status_pub_->publish(ros2_utils::make_string("running"));
        logger_.DEBUG() << "MAX threads NUM:" << THREAD_NUM << ext::Logger::endl;
        logger_.DEBUG() << "x_t:" << x_t_.transpose() << ext::Logger::endl;
        logger_.DEBUG() << "x_tar:" << x_tar_.value().transpose() << ext::Logger::endl;
        // mppi計算
        const std::vector<control_t>& u                     = mppi_->solve(x_t_, x_tar_.value());
        const std::vector<state_t>& opt_path                = mppi_->get_opt_path();
        const std::vector<std::vector<state_t>> sample_path = mppi_->get_sample_path();
        const std::vector<double>& cost                     = mppi_->get_cost();
        mpc_msgs::msg::ControlCommand cmd;
        cmd.header                      = ros2_utils::make_header(ROBOT_FRAME, rclcpp::Clock().now());
        control_params_.header          = cmd.header;
        control_params_.control_enabled = true;
        cmd.control_params              = control_params_;
        cmd.optimal_twists              = make_twist_multi_array(cmd.header, u);
        command_pub_->publish(cmd);
        // log設定
        log_.set("u_vx", u[0](0));
        log_.set("u_vy", u[0](1));
        log_.set("u_w", u[0](2));
        solve_time_pub_->publish(ros2_utils::make_float32(mppi_->get_solve_time()));
        nav_msgs::msg::Path opti_path_msg = make_nav_path(ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now()), opt_path);
        opti_path_pub_->publish(opti_path_msg);
        visualization_msgs::msg::MarkerArray samples_marker =
            make_samples_marker(ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now()), sample_path, cost);
        sample_path_marker_pub_->publish(samples_marker);
        // log設定
        log_.publish();
      });
      if (USE_SUB_GOAL) {
        sub_goal_end_srv_       = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end");
        global_planner_end_srv_ = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/global_path_planning/end");
        while (!sub_goal_end_srv_->wait_for_service(1s)) {
          if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Client interrupted while waiting for service");
            return;
          }
          RCLCPP_INFO(this->get_logger(), "waiting for service...");
        }
        while (!global_planner_end_srv_->wait_for_service(1s)) {
          if (!rclcpp::ok()) {
            RCLCPP_ERROR(this->get_logger(), "Client interrupted while waiting for service");
            return;
          }
          RCLCPP_INFO(this->get_logger(), "waiting for service...");
        }
      }
    }

    ~MPPIPathPlanning() { stop_cmd(); }

  private:
    int THREAD_NUM;
    // param
    bool HOLONOMIC;
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD;
    double lpf_xy_gain_;
    double lpf_theta_gain_;
    bool USE_SUB_GOAL;
    // log
    ext::Logger logger_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    // publisher
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr opti_path_pub_;
    rclcpp::Publisher<mpc_msgs::msg::ControlCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr solve_time_pub_;
    // rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr sample_path_marker_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;
    // service
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // client
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr sub_goal_end_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr global_planner_end_srv_;
    // vel
    geometry_msgs::msg::Twist odom_vel_;
    // mppi
    mpc_msgs::msg::ControlParams control_params_;
    std::optional<state_t> x_tar_;
    state_t x_t_;
    std::shared_ptr<MPPI::MPPIPathPlanner<DIM_U, DIM_X>> mppi_;
    // kinematic model
    state_t f(state_t x_t, control_t u_t, double dt) {
      control_t v_t, v_next;
      // 速度の一時遅れ計算(ローパスフィルタ)
      control_t MJ_v, MMJ_v;
      v_t << x_t(0), x_t(1), x_t(2);
      MJ_v << lpf_xy_gain_, lpf_xy_gain_, lpf_theta_gain_;
      MMJ_v                                   = control_t::Ones(3, 1) - MJ_v;
      Eigen::Matrix<double, DIM_U, DIM_U> MJ  = MJ_v.array().matrix().asDiagonal();
      Eigen::Matrix<double, DIM_U, DIM_U> MMJ = MMJ_v.array().matrix().asDiagonal();
      v_next                                  = MMJ * v_t + MJ * u_t;
      // 次の状態量計算
      state_t x_next;
      Eigen::Matrix<double, DIM_X, DIM_X> A;
      A << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, //
          0.0, 1.0, 0.0, 0.0, 0.0, 0.0,  //
          0.0, 0.0, 1.0, 0.0, 0.0, 0.0,  //
          0.0, 0.0, 0.0, 1.0, 0.0, 0.0,  //
          0.0, 0.0, 0.0, 0.0, 1.0, 0.0,  //
          0.0, 0.0, 0.0, 0.0, 0.0, 1.0;
      Eigen::Matrix<double, DIM_X, DIM_U> B;
      if (HOLONOMIC) {
        B << 0.0, 0.0, 0.0,                           //
            0.0, 0.0, 0.0,                            //
            0.0, 0.0, 0.0,                            //
            std::cos(x_t(5)), -std::sin(x_t(5)), 0.0, //
            std::sin(x_t(5)), std::cos(x_t(5)), 0.0,  //
            0.0, 0.0, 1.0;
      } else {
        B << 0.0, 0.0, 0.0,             //
            0.0, 0.0, 0.0,              //
            0.0, 0.0, 0.0,              //
            std::cos(x_t(5)), 0.0, 0.0, //
            std::sin(x_t(5)), 0.0, 0.0, //
            0.0, 0.0, 1.0;
      }
      x_t(0) = v_next(0);
      x_t(1) = v_next(1);
      x_t(2) = v_next(2);
      x_next = A * x_t + dt * B * u_t;
      return x_next;
    }
    // utility
    void stop_cmd() {
      mpc_msgs::msg::ControlCommand cmd;
      cmd.header                         = ros2_utils::make_header(ROBOT_FRAME, rclcpp::Clock().now());
      cmd.control_params.control_enabled = false;
      command_pub_->publish(cmd);
      if (USE_SUB_GOAL) {
        sub_goal_end();
        global_planner_end();
      }
    }

    void sub_goal_end() {
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = sub_goal_end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }

    void global_planner_end() {
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = global_planner_end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }

    state_t pose_to_vec6_t(const geometry_msgs::msg::Pose& pose, double vx = 0.0, double vy = 0.0, double w = 0.0) {
      state_t v;
      v(0) = vx;
      v(1) = vy;
      v(2) = w;
      v(3) = pose.position.x;
      v(4) = pose.position.y;
      v(5) = tf2::getYaw(pose.orientation);
      return v;
    }

    mpc_msgs::msg::TwistMultiArray make_twist_multi_array(const std_msgs::msg::Header& header, const std::vector<control_t>& u) {
      mpc_msgs::msg::TwistMultiArray twist_multi_array;
      twist_multi_array.header = header;
      std::vector<geometry_msgs::msg::TwistStamped> twists(u.size());
      for (int i = 0; i < (int)u.size(); i++) {
        twists.at(i).header          = header;
        twists.at(i).twist.linear.x  = u[i](0);
        twists.at(i).twist.linear.y  = u[i](1);
        twists.at(i).twist.angular.z = u[i](2);
      }
      twist_multi_array.twists = twists;
      return twist_multi_array;
    }

    nav_msgs::msg::Path make_nav_path(const std_msgs::msg::Header& header, const std::vector<state_t>& path) {
      nav_msgs::msg::Path ppath;
      ppath.header = header;
      std::vector<geometry_msgs::msg::PoseStamped> poses(path.size());
      for (int i = 0; i < (int)path.size(); i++) {
        poses.at(i).header = header;
        poses.at(i).pose   = ros2_utils::make_geometry_pose(path[i](3), path[i](4), 0.1, path[i](5));
      }
      ppath.poses = poses;
      return ppath;
    }

    visualization_msgs::msg::MarkerArray make_samples_marker(const std_msgs::msg::Header& header,
                                                             const std::vector<std::vector<state_t>>& sample_path, const std::vector<double>& cost) {
      double max_cost = *std::max_element(cost.begin(), cost.end());
      double min_cost = *std::min_element(cost.begin(), cost.end());
      visualization_msgs::msg::MarkerArray markers;
      size_t sample_num = sample_path.size();
      for (int i = 0; i < (int)sample_num; i++) {
        visualization_msgs::msg::Marker marker;
        marker.header             = header;
        marker.ns                 = "sample_path";
        marker.id                 = i;
        marker.type               = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action             = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x            = 0.01;
        marker.color.a            = 0.3;
        marker.color.g            = 0.5;
        double s                  = common_utils::transform_range<double>(cost[i], min_cost, max_cost, 0.0, 1.0);
        marker.color.r            = 1.0 - s;
        marker.color.b            = s;
        size_t path_num           = sample_path[i].size();
        // logger_.INFO() << path_num << ext::Logger::endl;
        for (int j = 0; j < (int)path_num; j++) {
          geometry_msgs::msg::Point p;
          p.x = sample_path[i][j](3);
          p.y = sample_path[i][j](4);
          p.z = 0.0;
          marker.points.push_back(p);
        }
        markers.markers.push_back(marker);
      }
      return markers;
    }
  };
} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::MPPIPathPlanning)
