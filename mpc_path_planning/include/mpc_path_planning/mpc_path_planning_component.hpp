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
// casadi
#include "casadi/casadi.hpp"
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
#include "mpc/mpc.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX

#define EXECUSION_POINT_VALUE 1000000000.0
#define OBSTACLE_DETECT_DEBUG_OUTPUT

using namespace std::chrono_literals;

namespace mpc_navigation {
  constexpr size_t DIM_U = 3;
  constexpr size_t DIM_X = 6;
  typedef Eigen::Matrix<double, DIM_U, 1> control_t;// [vx, vy, w]T
  typedef Eigen::Matrix<double, DIM_X, 1> state_t; // [vx, vy, w, x, y, theta]T

  class MPCPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    MPCPathPlanning(const rclcpp::NodeOptions& options) : MPCPathPlanning("", options) {}
    MPCPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("mpc_path_planning_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(get_logger(), "start mpc_path_planning_node");
      // get param
      std::string MAP_TOPIC        = param<std::string>("mpc_path_planning.topic_name.map", "/map");
      std::string TARGET_TOPIC     = param<std::string>("mpc_path_planning.topic_name.target", "/goal_pose");
      std::string ODOM_TOPIC       = param<std::string>("mpc_path_planning.topic_name.odom", "/odom");
      std::string INITPATH_TOPIC   = param<std::string>("mpc_path_planning.topic_name.init_path", "mpc_path_planning/init_path");
      std::string GLOBALPATH_TOPIC = param<std::string>("mpc_path_planning.topic_name.global_path", "global_path_planning/path");
      std::string OPTIPATH_TOPIC   = param<std::string>("mpc_path_planning.topic_name.opti_path", "mpc_path_planning/opti_path");
      // frame
      MAP_FRAME   = param<std::string>("mpc_path_planning.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("mpc_path_planning.tf_frame.robot_frame", "base_link");
      // setup
      PLANNING_PERIOD           = param<double>("mpc_path_planning.planning_period", 0.001);
      std::string LOG_LEVEL_STR = param<std::string>("mpc_path_planning.log_level", "DEBUG"); // DEBUG, INFO, WARN, ERROR, NONE
      logger_.set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      USE_SUB_GOAL = param<bool>("mpc_path_planning.use_sub_goal", false);
      // mpc
      MPC::param_t<DIM_U, DIM_X> mpc_param;
      mpc_param.T                    = param<int>("mpc_path_planning.mpc.T", 40);
      mpc_param.dt                   = param<double>("mpc_path_planning.mpc.dt", 0.06);
      double xy_vel_time_constant    = param<double>("mpc_path_planning.mpc.xy_vel_time_constant", 0.0);
      double theta_vel_time_constant = param<double>("mpc_path_planning.mpc.theta_vel_time_constant", 0.0);
      lpf_xy_gain_                   = mpc_param.dt / (mpc_param.dt + xy_vel_time_constant);
      lpf_theta_gain_                = mpc_param.dt / (mpc_param.dt + theta_vel_time_constant);
      logger_.INFO() << "lpf_xy_gain:" << lpf_xy_gain_ << ext::Logger::endl;
      logger_.INFO() << "lpf_theta_gain:" << lpf_theta_gain_ << ext::Logger::endl;
      mpc_param.holonomic                     = param<bool>("mpc_path_planning.mpc.holonomic", false);
      mpc_param.pos_error                     = param<double>("mpc_path_planning.mpc.pos_error", 100.0);
      mpc_param.forward_only                  = param<bool>("mpc_path_planning.mpc.forward_only", false);
      mpc_param.min_vel                       = param<double>("mpc_path_planning.mpc.min_vel", 0.0);         // [m/s]
      mpc_param.max_vel                       = param<double>("mpc_path_planning.mpc.max_vel", 1.0);         // [m/s]
      mpc_param.min_angular                   = param<double>("mpc_path_planning.mpc.min_angular", 0.0);     // [rad/s]
      mpc_param.max_angular                   = param<double>("mpc_path_planning.mpc.max_angular", 1.0);     // [rad/s]
      mpc_param.max_acc                       = param<double>("mpc_path_planning.mpc.max_acc", 0.98);        // [m/s^2]
      mpc_param.max_angular_acc               = param<double>("mpc_path_planning.mpc.max_angular_acc", 1.0); // [rad/s^2]
      mpc_param.terminal_distance             = param<double>("mpc_path_planning.mpc.terminal_distance", 0.0);
      mpc_param.warm_start_latest_gpl_norm    = param<double>("mpc_path_planning.mpc.warm_start.latest_gpl_norm", 0.5);
      mpc_param.warm_start_latest_target_norm = param<double>("mpc_path_planning.mpc.warm_start.latest_target_norm", 0.01);
      mpc_param.state_weight                  = common_utils::set_vectorx<double>(
                                   param<std::vector<double>>("mpc_path_planning.mpc.weight.state", std::vector<double>{10, 10, 6, 200, 200, 60}))
                                   .array()
                                   .matrix();
      mpc_param.final_state_weight = common_utils::set_vectorx<double>(param<std::vector<double>>("mpc_path_planning.mpc.weight.final_state",
                                                                                                  std::vector<double>{10, 10, 6, 200, 200, 60}))
                                         .array()
                                         .matrix();
      mpc_param.control_weight =
          common_utils::set_vectorx<double>(param<std::vector<double>>("mpc_path_planning.mpc.weight.control", std::vector<double>{3, 3, 2}))
              .array()
              .matrix();
      mpc_param.diff_control_weight =
          common_utils::set_vectorx<double>(param<std::vector<double>>("mpc_path_planning.mpc.weight.diff_control", std::vector<double>{3, 3, 2}))
              .array()
              .matrix();
      logger_.INFO() << "state_weight:" << mpc_param.state_weight.transpose() << ext::Logger::endl;
      logger_.INFO() << "final_state_weight:" << mpc_param.final_state_weight.transpose() << ext::Logger::endl;
      logger_.INFO() << "control_weight:" << mpc_param.control_weight.transpose() << ext::Logger::endl;
      logger_.INFO() << "diff_control_weight:" << mpc_param.diff_control_weight.transpose() << ext::Logger::endl;
      std::string IPOPT_SB = param<std::string>("mpc_path_planning.mpc.ipopt.sb", "yes");
      std::string IPOPT_LINEAR_SOLVER =
          param<std::string>("mpc_path_planning.mpc.ipopt.linear_solver", "mumps"); // mumpsは遅い ma27はHSLライブラリ必要
      int IPOPT_MAX_ITER          = param<int>("mpc_path_planning.mpc.ipopt.max_iter", 500);
      double IPOPT_ACCEPTABLE_TOL = param<double>("mpc_path_planning.mpc.ipopt.acceptable_tol", 0.000001);
      double IPOPT_COMPL_INF_TOL  = param<double>("mpc_path_planning.mpc.ipopt.compl_inf_tol", 0.0001);
      auto solver_option          = [&]() -> casadi::Dict {
        return {
            {"ipopt.sb", IPOPT_SB.c_str()},                       // コンソールにヘッダを出力しない
            {"ipopt.linear_solver", IPOPT_LINEAR_SOLVER.c_str()}, // mumpsは遅い ma27はHSLライブラリ必要
            {"ipopt.max_iter", IPOPT_MAX_ITER},
            {"ipopt.acceptable_tol", IPOPT_ACCEPTABLE_TOL},
            {"ipopt.compl_inf_tol", IPOPT_COMPL_INF_TOL},
            //{"ipopt.tol", 1.0e-8},
            {"ipopt.print_level", 0},
            {"print_time", false},
            {"ipopt.warm_start_init_point", "yes"},
            // {"ipopt.hessian_approximation", "limited-memory"},//ヘッシアン近似（準ニュートン法）を行い反復一回あたりの計算は早くなる
            {"ipopt.fixed_variable_treatment", "make_constraint"}, // 固定変数をどのように処理するか make_constraint : 変数を固定する等価制約を追加
            {"expand", true},
        };
      };
      mpc_param.solver_option = solver_option();
      // mpc_config_.solver_option = MPCPathPlanner::default_solver_option();//default 設定
      control_params_.control_enabled = false;
      control_params_.dt              = mpc_param.dt;
      OBSTACLE_DETECT_DIST            = param<double>("mpc_path_planning.obstacle_detect.dist", 5.0);
      MAX_OBSTACLE_SIZE               = param<double>("mpc_path_planning.obstacle_detect.max_obstacle_size", 0.005);
      MIN_OBSTACLE_SIZE               = param<double>("mpc_path_planning.obstacle_detect.min_obstacle_size", 0.005);
      OBSTACLES_MAX_SIZE              = static_cast<size_t>(param<int>("mpc_path_planning.obstacle_detect.list_size", 5));
      NEARBY_OBSTACLE_LIMIT           = param<double>("mpc_path_planning.obstacle_detect.nearby_obstacle_limit", 0.8);
      // init
      RCLCPP_INFO(get_logger(), "Initialization !");
      HALF_OBSTACLE_DETECT_DIST = OBSTACLE_DETECT_DIST / 2.0;
      x_tar_                    = std::nullopt;
      obstacles_marker_.markers.resize(OBSTACLES_MAX_SIZE);
      if (!mpc_param.holonomic)
        mpc_ = std::make_shared<MPC::MPCPathPlanner<DIM_U, DIM_X>>(mpc_param, two_wheeled_model(mpc_param));
      else
        mpc_ = std::make_shared<MPC::MPCPathPlanner<DIM_U, DIM_X>>(mpc_param, omni_directional_model(mpc_param));
      mpc_->set_log_level(ext::get_log_level(LOG_LEVEL_STR));
      // 追加の制約等設定
      auto init_func      = std::bind(&MPCPathPlanning::init_parameter, this, std::placeholders::_1);
      auto add_cost_func  = std::bind(&MPCPathPlanning::add_cost_function, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3);
      auto add_const_func = std::bind(&MPCPathPlanning::add_constraints, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3);
      auto set_param_func = std::bind(&MPCPathPlanning::set_user_param, this, std::placeholders::_1);
      mpc_->set_user_function(init_func, add_cost_func, add_const_func, set_param_func);
      mpc_->init_solver();
      // publisher
      init_path_pub_  = create_publisher<nav_msgs::msg::Path>(INITPATH_TOPIC, rclcpp::QoS(10));
      opti_path_pub_  = create_publisher<nav_msgs::msg::Path>(OPTIPATH_TOPIC, rclcpp::QoS(10).reliable());
      command_pub_    = create_publisher<mpc_msgs::msg::ControlCommand>("/mpc_nav/control_command", rclcpp::QoS(10).reliable());
      solve_time_pub_ = create_publisher<std_msgs::msg::Float32>("/mpc_nav/solve_time", rclcpp::QoS(5));
      obstacles_pub_  = create_publisher<visualization_msgs::msg::MarkerArray>("mpc_path_planning/obstacles", rclcpp::QoS(5));
      nav_status_pub_ = create_publisher<std_msgs::msg::String>("/mpc_nav/nav_status", rclcpp::QoS(5));
      // subscriber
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
      global_path_sub_ =
          create_subscription<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::Path::SharedPtr msg) {
            ext::Pathd path = ros2_utils::make_path(*msg);
            mpc_->set_global_path(path);
          });
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(ODOM_TOPIC, rclcpp::QoS(10),
                                                               [&](nav_msgs::msg::Odometry::SharedPtr msg) { odom_vel_ = msg->twist.twist; });
      map_sub_  = create_subscription<nav_msgs::msg::OccupancyGrid>(MAP_TOPIC, rclcpp::QoS(10).reliable(),
                                                                    [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
                                                                     map_ = ros2_utils::make_gridmap(*msg);
                                                                     obstacles_detect();
                                                                   });
      log_.init_data_logger({"vx", "vy", "w", "u_vx", "u_vy", "u_w", "x_t", "y_t", "theta_t", "x_tar", "y_tar", "theta_tar"});
      publish_clock("/mpc_nav/control_clock", 1ms, rclcpp::QoS(10).reliable());
      // service
      reset_srv_ = create_service<std_srvs::srv::SetBool>(
          "/planner/reset", [&](const std_srvs::srv::SetBool::Request::SharedPtr req, const std_srvs::srv::SetBool::Response::SharedPtr res) {
            res->success = true;
            res->message = req->data ? "planner reset!" : " ";
            if (req->data) {
              x_tar_ = std::nullopt;
              stop_cmd();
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
            RCLCPP_INFO(get_logger(), "planner end!");
            nav_status_pub_->publish(ros2_utils::make_string("end"));
          });
      timer_                  = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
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
          obstacle_z_    = transform.translation.z;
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
        logger_.DEBUG() << "x_t:" << x_t_.transpose() << ext::Logger::endl;
        logger_.DEBUG() << "x_tar:" << x_tar_.value().transpose() << ext::Logger::endl;
        // mpc計算
        const std::vector<control_t>& u = mpc_->solve(x_t_, x_tar_.value());
        const ext::Pathd& opt_path        = mpc_->get_opt_path();
        const ext::Pathd& init_path       = mpc_->get_init_path();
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
        solve_time_pub_->publish(ros2_utils::make_float32(mpc_->get_solve_time()));
        opti_path_pub_->publish(ros2_utils::make_nav_path(ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now()), opt_path));
        init_path_pub_->publish(ros2_utils::make_nav_path(ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now()), init_path));
        // // log設定
        log_.publish();
      });
      global_planner_end_srv_ = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/global_path_planning/end");
      if (USE_SUB_GOAL) {
        sub_goal_end_srv_ = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end");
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

    ~MPCPathPlanning() { stop_cmd(); }

  private:
    bool end_;
    bool planner_stop_;
    bool controller_running_;
    bool planner_running_;
    bool global_planner_running_;
    bool get_clock_;
    bool USE_SUB_GOAL;
    // param
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD;
    double OBSTACLE_DETECT_DIST;
    double HALF_OBSTACLE_DETECT_DIST;
    size_t OBSTACLES_MAX_SIZE;
    double MAX_OBSTACLE_SIZE;
    double MIN_OBSTACLE_SIZE;
    double NEARBY_OBSTACLE_LIMIT;
    double lpf_xy_gain_;
    double lpf_theta_gain_;
    // log
    ext::Logger logger_;
    // timer
    rclcpp::Time start_time_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    // publisher
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr init_path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr opti_path_pub_;
    rclcpp::Publisher<mpc_msgs::msg::ControlCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr solve_time_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr obstacles_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;
    // service
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // Client
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr sub_goal_end_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr global_planner_end_srv_;
    // vel
    geometry_msgs::msg::Twist odom_vel_;
    // planner
    std::optional<ext::GridMap> map_;
    mpc_msgs::msg::ControlParams control_params_;
    std::optional<state_t> x_tar_;
    state_t x_t_;
    std::shared_ptr<MPC::MPCPathPlanner<DIM_U, DIM_X>> mpc_;

    // model
    // 離散化した全方位移動ロボットモデル
    // 入力量: 各軸方向の速度入力、実際の機体速度はこの入力に遅れが生じたものであるとする
    // 状態量: [vel_x, vel_y, vel_theta, pos_x, pos_y, pos_theta]^T
    // いずれも静止座標系
    casadi::Function omni_directional_model(MPC::param_t<DIM_U, DIM_X> param) {
      using namespace casadi;
      // 状態量
      MX vel   = MX::sym("vel", 3);
      MX pos   = MX::sym("pos", 3);
      MX state = MX::vertcat({vel, pos});

      // 入力量
      MX control = MX::sym("control", 3);

      MX MJ         = MX::vertcat({lpf_xy_gain_, lpf_xy_gain_, lpf_theta_gain_});
      MX MMJ        = MX::ones(3) - MJ;
      MX vel_next   = times(MMJ, vel) + times(MJ, control);
      MX pos_next   = pos + param.dt * MX::vertcat({vel_next(0) * cos(pos(2)) - vel_next(1) * sin(pos(2)),
                                                    vel_next(0) * sin(pos(2)) + vel_next(1) * cos(pos(2)), vel_next(2)});
      MX state_next = MX::vertcat({vel_next, pos_next});
      return casadi::Function("omni_disc_model", {state, control}, {state_next});
    }
    // 離散化した対向二輪ロボットモデル
    // 入力量: 各軸方向の速度入力、実際の機体速度はこの入力に遅れが生じたものであるとする
    // 状態量: [vel_x, vel_y, vel_theta, pos_x, pos_y, pos_theta]^T
    // いずれも静止座標系
    casadi::Function two_wheeled_model(MPC::param_t<DIM_U, DIM_X> param) {
      using namespace casadi;
      // 状態量
      MX vel   = MX::sym("vel", 3);
      MX pos   = MX::sym("pos", 3);
      MX state = MX::vertcat({vel, pos});

      // 入力量
      MX control = MX::sym("control", 3);

      MX MJ         = MX::vertcat({lpf_xy_gain_, 0.0, lpf_theta_gain_});
      MX MMJ        = MX::vertcat({1.0, 0.0, 1.0}) - MJ;
      MX vel_next   = times(MMJ, vel) + times(MJ, control);
      MX pos_next   = pos + param.dt * MX::vertcat({vel_next(0) * cos(pos(2)), vel_next(0) * sin(pos(2)), vel_next(2)});
      MX state_next = MX::vertcat({vel_next, pos_next});
      return casadi::Function("two_wheeled_disc_model", {state, control}, {state_next});
    }

    // utility
    void stop_cmd() {
      mpc_msgs::msg::ControlCommand cmd;
      cmd.header                         = ros2_utils::make_header(ROBOT_FRAME, rclcpp::Clock().now());
      cmd.control_params.control_enabled = false;
      command_pub_->publish(cmd);
      global_planner_end();
      if (USE_SUB_GOAL) sub_goal_end();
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

    // 障害物検出
    struct obstacle_t {
      Eigen::Vector2d pos;
      double dist;
      bool operator<(const obstacle_t& o) const { return o.dist < dist; };
    };
    double obstacle_z_;
    std::priority_queue<obstacle_t> obstacles_;
    visualization_msgs::msg::MarkerArray obstacles_marker_;
    Eigen::Vector3d obstacle_size_;

    void clear_obstacles() {
      std::priority_queue<obstacle_t> empty;
      obstacles_ = empty; // 要素の削除
    }

    std::pair<casadi::DM, casadi::DM> set_obstacle(std_msgs::msg::ColorRGBA color) {
      using namespace casadi;
      using Sl                     = casadi::Slice;
      casadi::DM dm_obstacles      = DM::zeros(2, OBSTACLES_MAX_SIZE);
      casadi::DM dm_obstacles_size = MPC::set_value(Eigen::VectorXd(obstacle_size_.head(2)));
      obstacle_t pre_obs;
      casadi::DM dm_obs = DM::zeros(2);
      for (size_t i = 0; i < OBSTACLES_MAX_SIZE; i++) {
        Eigen::Vector2d obs_p = {EXECUSION_POINT_VALUE, EXECUSION_POINT_VALUE};
        if (!obstacles_.empty()) {
          obstacle_t obstacle = obstacles_.top();
          if (i != 0) {
            Eigen::Vector2d diff = pre_obs.pos - obstacle.pos;
            if (diff.norm() >= (NEARBY_OBSTACLE_LIMIT * obstacle_size_.z()))
              obs_p = obstacle.pos;
            else { // 近い障害物は破棄
              i--;
              obstacles_.pop();
              continue;
            }
          } else
            obs_p = obstacle.pos;
          pre_obs = obstacle;
          obstacles_.pop();
        }
        MPC::set_value(dm_obs, Eigen::VectorXd(obs_p));
        dm_obstacles(Sl(), i) = dm_obs;
        obstacles_marker_.markers.at(i) =
            ros2_utils::make_circle_maker(ros2_utils::make_header(MAP_FRAME, get_now()), ros2_utils::make_geometry_vector3(obs_p), i, color,
                                          ros2_utils::make_geometry_vector3(obstacle_size_));
      }
      return std::make_pair(dm_obstacles, dm_obstacles_size);
    }

    void obstacles_detect() {
      if (map_) {
        auto start            = now();
        Eigen::Vector2d robot = x_t_.tail(3).head(2);
        // obstacle_z_    = 0.0;
        clear_obstacles();
        // 探索範囲計算
        Eigen::Vector2d start_cell = map_.value().get_grid_pos(robot.x() - HALF_OBSTACLE_DETECT_DIST, robot.y() - HALF_OBSTACLE_DETECT_DIST);
        Eigen::Vector2d end_cell   = map_.value().get_grid_pos(robot.x() + HALF_OBSTACLE_DETECT_DIST, robot.y() + HALF_OBSTACLE_DETECT_DIST);
        size_t start_x             = static_cast<size_t>(start_cell.x());
        size_t start_y             = static_cast<size_t>(start_cell.y());
        size_t end_x               = static_cast<size_t>(end_cell.x());
        size_t end_y               = static_cast<size_t>(end_cell.y());
        if (!(0 <= start_cell.x() && start_cell.x() < map_.value().info.width)) start_x = 0;
        if (!(0 <= start_cell.y() && start_cell.y() < map_.value().info.height)) start_y = 0;
        if (!(0 <= end_cell.x() && end_cell.x() < map_.value().info.width)) end_x = map_.value().info.width;
        if (!(0 <= end_cell.y() && end_cell.y() < map_.value().info.height)) end_y = map_.value().info.height;
#if defined(OBSTACLE_DETECT_DEBUG_OUTPUT)
        logger_.DEBUG() << "---------------------------------------------------" << ext::Logger::endl;
        logger_.DEBUG() << "start cell:" << start_x << "," << start_y << ext::Logger::endl;
        logger_.DEBUG() << "end cell:" << end_x << "," << end_y << ext::Logger::endl;
#endif
        // 障害物探索
        for (size_t y = start_y; y < end_y; y++) {
          for (size_t x = start_x; x < end_x; x++) {
            if (map_.value().is_wall(x, y)) {
              Eigen::Vector2d obstacle = map_.value().grid_to_pos(x, y);
              double dist              = (obstacle - robot).norm();
              obstacles_.push({obstacle, dist});
            }
          }
        }
        // 障害物サイズ計算
        double vel = x_t_.head(2).norm();
        if (vel > mpc_->get_param().max_vel) vel = mpc_->get_param().max_vel;
        double obstacle_size = common_utils::transform_range<double>(vel, 0.0, mpc_->get_param().max_vel, MIN_OBSTACLE_SIZE, MAX_OBSTACLE_SIZE);
        double theta         = x_t_(5);
        double x_size        = MIN_OBSTACLE_SIZE + (obstacle_size - MIN_OBSTACLE_SIZE) * std::abs(std::cos(theta));
        double y_size        = MIN_OBSTACLE_SIZE + (obstacle_size - MIN_OBSTACLE_SIZE) * std::abs(std::sin(theta));
        obstacle_size_       = {x_size, y_size, obstacle_size};
#if defined(OBSTACLE_DETECT_DEBUG_OUTPUT)
        logger_.DEBUG() << "---------------------------------------------------" << ext::Logger::endl;
        logger_.DEBUG() << "vel:" << vel << ext::Logger::endl;
        logger_.DEBUG() << "obstacle_size:" << obstacle_size_.transpose() << ext::Logger::endl;
#endif
#if defined(OBSTACLE_DETECT_DEBUG_OUTPUT)
        logger_.DEBUG() << "obstacles size:" << obstacles_.size() << ext::Logger::endl;
        logger_.DEBUG() << "obstacles detect time:" << (now() - start).seconds() << ext::Logger::endl;
#endif
      }
    }

    // MPU追加制約
    casadi::MX mx_obstacles_, mx_obstacles_size_;
    void init_parameter(casadi::Opti& opti) {
      mx_obstacles_      = opti.parameter(2, OBSTACLES_MAX_SIZE); // 障害物パラメータ
      mx_obstacles_size_ = opti.parameter(2);
    }

    void add_cost_function(casadi::MX& cost, const casadi::MX& X, const casadi::MX& U) {} // ユーザー定義コスト関数の追加

    void add_constraints(casadi::Opti& opti, const casadi::MX& X, const casadi::MX& U) // ユーザー定義制約の追加
    {
      using namespace casadi;
      using Sl = casadi::Slice;
      for (size_t i = 1; i < (size_t)X.size2(); i++) {
        for (size_t j = 0; j < OBSTACLES_MAX_SIZE; j++) {
          opti.subject_to(MPC::get_guard_circle_subject(X(Sl(3, 5), i), mx_obstacles_(Sl(0, 2), j),
                                                        MX::vertcat({mx_obstacles_size_(Sl(0)), mx_obstacles_size_(Sl(1))}),
                                                        "keep out")); // 障害物制約
        }
      }
    }

    void set_user_param(casadi::Opti& opti) // ユーザー定義パラメータの設定
    {
      auto dm_obstacles = set_obstacle(ros2_utils::make_color(1.0, 0.0, 0.0, 0.1));
      opti.set_value(mx_obstacles_, dm_obstacles.first);       // 障害物の位置追加
      opti.set_value(mx_obstacles_size_, dm_obstacles.second); // 障害物のsize追加
      obstacles_pub_->publish(obstacles_marker_);
    }
  };
} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::MPCPathPlanning)