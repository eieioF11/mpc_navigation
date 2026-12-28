#pragma once
#include <algorithm>
#include <array>
#include <cctype>
#include <execution>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <queue>
#include <sstream>
#include <stdexcept>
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
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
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
// terrain 2.5D
#include "mpc_terrain/footprint_ros_param.hpp"
#include "mpc_terrain/terrain_map_25d.hpp"
// planner
#include "planner/base_path_planner.hpp"
#include "planner/motion_model.hpp"
#include "planner/planner_factory.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX

using namespace std::chrono_literals;
namespace mpc_navigation {
  constexpr size_t DIM_U = 3;
  constexpr size_t DIM_X = 6;
  typedef Eigen::Matrix<double, DIM_U, 1> control_t; // [vx, vy, w]T
  typedef Eigen::Matrix<double, DIM_X, 1> state_t;   // [vx, vy, w, x, y, theta]T
  const std::unordered_map<std::string, size_t> VECTOR_MAP = {{"vx", 0}, {"vy", 1}, {"w", 2}, {"x", 3}, {"y", 4}, {"yaw", 5}};

  class MPCPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    MPCPathPlanning(const rclcpp::NodeOptions& options) : MPCPathPlanning("", options) {}
    MPCPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("mpc_path_planner_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      using namespace common_utils;
      RCLCPP_INFO(get_logger(), "start mpc_path_planner_node");
      THREAD_NUM = omp_get_max_threads();
      x_tar_     = std::nullopt;
      // frame
      MAP_FRAME   = param<std::string>("mpc_path_planner.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("mpc_path_planner.tf_frame.robot_frame", "base_link");
      // topic name
      std::string MAP_TOPIC         = param<std::string>("mpc_path_planner.topic_name.map", "/lrf/storage_map");
      std::string CLOUD_TOPIC       = param<std::string>("mpc_path_planner.topic_name.pointcloud", "/scan_matcher/out_points");
      std::string MAP_CLOUD_TOPIC   = param<std::string>("mpc_path_planner.topic_name.map_pointcloud", "/map_builder/global_map");
      std::string TARGET_TOPIC      = param<std::string>("mpc_path_planner.topic_name.target", "/goal_pose");
      std::string ODOM_TOPIC        = param<std::string>("mpc_path_planner.topic_name.odom", "/odom");
      std::string OPTI_PATH_TOPIC   = param<std::string>("mpc_path_planner.topic_name.opti_path", "mpc/opti_path");
      std::string SAMPLE_PATH_TOPIC = param<std::string>("mpc_path_planner.topic_name.sample_path", "mpc/sample_path");
      // param
      PLANNING_PERIOD           = param<double>("mpc_path_planner.planning_period", 0.1);
      std::string LOG_LEVEL_STR = param<std::string>("mpc_path_planner.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("mpc_path_planner_node", LOG_LEVEL_STR);
      USE_SUB_GOAL              = param<bool>("mpc_path_planner.use_sub_goal", false);
      USE_3D_MAP                = param<bool>("mpc_path_planner.use_3d_map", false);
      PLANNER_TYPE              = param<std::string>("mpc_path_planner.planner_type", "mppi"); // "mppi" or "ilqr"

      if (USE_3D_MAP) {
        terrain_config_.resolution             = param<double>("mpc_path_planner.terrain.resolution", 0.1);
        terrain_config_.width                  = param<double>("mpc_path_planner.terrain.width", 15.0);
        terrain_config_.height                 = param<double>("mpc_path_planner.terrain.height", 15.0);
        terrain_config_.robot_height           = param<double>("mpc_path_planner.terrain.robot_height", 0.8);
        terrain_config_.ground_clearance       = param<double>("mpc_path_planner.terrain.ground_clearance", 0.12);
        terrain_config_.max_step_height        = param<double>("mpc_path_planner.terrain.max_step_height", 0.15);
        terrain_config_.max_slope_deg          = param<double>("mpc_path_planner.terrain.max_slope_deg", 25.0);
        terrain_config_.inflation_radius       = param<double>("mpc_path_planner.terrain.inflation_radius", 0.38);
        terrain_config_.slope_cost_weight      = param<double>("mpc_path_planner.terrain.slope_cost_weight", 0.15);
        terrain_config_.unknown_cost           = param<double>("mpc_path_planner.terrain.unknown_cost", 0.0);
        terrain_config_.z_window_below         = param<double>("mpc_path_planner.terrain.z_window_below", 1.5);
        terrain_config_.z_window_above         = param<double>("mpc_path_planner.terrain.z_window_above", 2.0);
        terrain_config_.aerial_mode            = param<bool>("mpc_path_planner.terrain.aerial_mode", false);
        terrain_config_.aerial_clearance_below = param<double>("mpc_path_planner.terrain.aerial_clearance_below", 0.35);
        terrain_config_.aerial_clearance_above = param<double>("mpc_path_planner.terrain.aerial_clearance_above", 0.35);
        terrain_config_.footprint              = mpc_terrain::load_footprint_from_node(*this, "mpc_path_planner.robot_footprint");
        terrain_update_period_                 = param<double>("mpc_path_planner.terrain.update_period", 0.2);
      }

      // 共通 MPC パラメータ
      mpc_param_.T  = static_cast<size_t>(param<int>("mpc_path_planner.mpc.T", 40));
      mpc_param_.dt = param<double>("mpc_path_planner.mpc.dt", 0.01);
      Eigen::VectorXd state_weight_vec = common_utils::set_vectorx<double>(
          param<std::vector<double>>("mpc_path_planner.mpc.weight.state", std::vector<double>{10.0, 0.0, 1.0, 800.0, 800.0, 0.0}));
      Eigen::VectorXd control_weight_vec =
          common_utils::set_vectorx<double>(param<std::vector<double>>("mpc_path_planner.mpc.weight.control", std::vector<double>{2.0, 0.0, 5.0}));
      Eigen::VectorXd terminal_weight_vec = common_utils::set_vectorx<double>(
          param<std::vector<double>>("mpc_path_planner.mpc.weight.terminal", std::vector<double>{0.0, 0.0, 0.0, 1200.0, 1200.0, 1.0}));
      mpc_param_.Q                   = state_weight_vec.array().matrix().asDiagonal();
      mpc_param_.R                   = control_weight_vec.array().matrix().asDiagonal();
      mpc_param_.Q_T                 = terminal_weight_vec.array().matrix().asDiagonal();
      mpc_param_.obstacle_cost       = param<double>("mpc_path_planner.mpc.obstacle_cost", 2000.0);
      mpc_param_.terminal_distance   = param<double>("mpc_path_planner.mpc.terminal_distance", 0.1);
      mpc_param_.angle_normalization = param<bool>("mpc_path_planner.mpc.angle_normalization", true);
      mpc_param_.use_cost_map        = param<bool>("mpc_path_planner.cost_map", true);
      mpc_param_.max_cost_map_value  = param<double>("mpc_path_planner.max_cost_map_value", 0.7);
      mpc_param_.min_cost_map_value  = param<double>("mpc_path_planner.min_cost_map_value", 0.5);
      mpc_param_.num_threads         = param<int>("mpc_path_planner.num_threads", std::min(THREAD_NUM, 2));
      mpc_param_.vector_map          = VECTOR_MAP;
      HOLONOMIC                      = param<bool>("mpc_path_planner.holonomic", false);
      const std::string motion_str   = param<std::string>("mpc_path_planner.motion_model", "");
      const auto motion_model_type   = parse_motion_model(motion_str, HOLONOMIC);
      HOLONOMIC                      = (motion_model_type == MotionModelType::Holonomic);
      const double wheelbase         = std::max(0.05, param<double>("mpc_path_planner.ackermann.wheelbase", 0.54));
      const double max_steer_angle   = std::clamp(param<double>("mpc_path_planner.ackermann.max_steer_angle", 0.58), 0.05, 1.35);
      mpc_param_.motion_model        = motion_model_type;
      mpc_param_.holonomic           = HOLONOMIC;
      mpc_param_.wheelbase           = wheelbase;
      mpc_param_.max_steer_angle     = max_steer_angle;
      control_params_.holonomic      = HOLONOMIC;

      std::vector<double> min_vel    = param<std::vector<double>>("mpc_path_planner.min_vel", std::vector<double>{-0.3, 0.0, -1.0});
      std::vector<double> max_vel    = param<std::vector<double>>("mpc_path_planner.max_vel", std::vector<double>{0.3, 0.0, 1.0});
      min_vel_                       = {min_vel[0], min_vel[1], min_vel[2]};
      max_vel_                       = {max_vel[0], max_vel[1], max_vel[2]};
      if (motion_model_type == MotionModelType::Ackermann) {
        min_vel_[1] = 0.0;
        max_vel_[1] = 0.0;
        min_vel_[2] = -max_steer_angle;
        max_vel_[2] = max_steer_angle;
      }
      double xy_vel_time_constant    = param<double>("mpc_path_planner.xy_vel_time_constant", 0.0);
      double theta_vel_time_constant = param<double>("mpc_path_planner.theta_vel_time_constant", 0.0);
      lpf_xy_gain_                   = mpc_param_.dt / (mpc_param_.dt + xy_vel_time_constant);
      lpf_theta_gain_                = mpc_param_.dt / (mpc_param_.dt + theta_vel_time_constant);

      MotionModelConfig model_cfg;
      model_cfg.type            = motion_model_type;
      model_cfg.lpf_xy_gain     = lpf_xy_gain_;
      model_cfg.lpf_theta_gain  = lpf_theta_gain_;
      model_cfg.wheelbase       = wheelbase;
      model_cfg.max_steer_angle = max_steer_angle;
      kinematic_model_.set_config(model_cfg);

      // MPPI 固有パラメータ
      mpc_param_.mppi.K                  = static_cast<size_t>(param<int>("mpc_path_planner.mppi.K", 500));
      mpc_param_.mppi.J                  = param<double>("mpc_path_planner.mppi.J", 0.1);
      mpc_param_.mppi.lambda             = param<double>("mpc_path_planner.mppi.lambda", 1.0);
      mpc_param_.mppi.alpha              = param<double>("mpc_path_planner.mppi.alpha", 0.2);
      mpc_param_.mppi.window_size        = param<double>("mpc_path_planner.mppi.window_size", 70.0);
      mpc_param_.mppi.lambda_auto_tuning = param<bool>("mpc_path_planner.mppi.lambda_auto_tuning", true);
      Eigen::VectorXd sigma_vec          = common_utils::set_vectorx<double>(
          param<std::vector<double>>("mpc_path_planner.mppi.sigma", std::vector<double>{0.5, 0.0001, 2.5}));
      mpc_param_.mppi.sigma = sigma_vec.array().matrix().asDiagonal();

      // iLQR 固有パラメータ
      mpc_param_.ilqr.max_iter      = static_cast<size_t>(param<int>("mpc_path_planner.ilqr.max_iter", 15));
      mpc_param_.ilqr.reg_init      = param<double>("mpc_path_planner.ilqr.reg_init", 1e-3);
      mpc_param_.ilqr.reg_factor    = param<double>("mpc_path_planner.ilqr.reg_factor", 10.0);
      mpc_param_.ilqr.reg_min       = param<double>("mpc_path_planner.ilqr.reg_min", 1e-7);
      mpc_param_.ilqr.reg_max       = param<double>("mpc_path_planner.ilqr.reg_max", 1e6);
      mpc_param_.ilqr.cost_tol      = param<double>("mpc_path_planner.ilqr.cost_tol", 1e-4);
      mpc_param_.ilqr.fd_eps        = param<double>("mpc_path_planner.ilqr.fd_eps", 1e-6);
      mpc_param_.ilqr.u_diff_weight = param<double>("mpc_path_planner.ilqr.u_diff_weight", 20.0);
      mpc_param_.ilqr.yaw_stop_tol  = param<double>("mpc_path_planner.ilqr.yaw_stop_tol", 0.05);

      logger_->info("sigma:\n{}", eigen_to_string(mpc_param_.mppi.sigma));
      logger_->info("Q:\n{}", eigen_to_string(mpc_param_.Q));
      logger_->info("R:\n{}", eigen_to_string(mpc_param_.R));
      logger_->info("Q_T:\n{}", eigen_to_string(mpc_param_.Q_T));

      RCLCPP_INFO(get_logger(),
                  "planner=%s (available: [%s]), motion_model=%s (wheelbase=%.2f, max_steer=%.2f rad), use_3d_map=%s, holonomic=%s, use_sub_goal=%s, target_topic=%s, map_topic=%s",
                  PLANNER_TYPE.c_str(), PlannerFactory<DIM_U, DIM_X>::available_planners_str().c_str(),
                  motion_model_to_string(motion_model_type).c_str(), wheelbase, max_steer_angle, USE_3D_MAP ? "true" : "false",
                  HOLONOMIC ? "true" : "false", USE_SUB_GOAL ? "true" : "false", TARGET_TOPIC.c_str(),
                  USE_3D_MAP ? CLOUD_TOPIC.c_str() : MAP_TOPIC.c_str());

      dyn_fn_     = [this](state_t x_s, control_t u_s, double dt) { return this->f(x_s, u_s, dt); };
      dyn_jac_fn_ = [this](const state_t& x_s, const control_t& u_s, double dt, BasePathPlanner<DIM_U, DIM_X>::FxMat& fx,
                           BasePathPlanner<DIM_U, DIM_X>::FuMat& fu) { this->f_jacobian(x_s, u_s, dt, fx, fu); };
      if (!switch_planner(PLANNER_TYPE)) {
        throw std::invalid_argument("Unsupported planner_type: " + PLANNER_TYPE);
      }

      control_params_.control_enabled = false;
      control_params_.dt              = mpc_param_.dt;
      // publisher
      log_.init_data_logger({"vx", "vy", "w", "u_vx", "u_vy", "u_w", "x_t", "y_t", "theta_t", "x_tar", "y_tar", "theta_tar"});
      publish_clock("/mpc_nav/control_clock", 1ms, rclcpp::QoS(10).reliable());
      command_pub_            = create_publisher<mpc_msgs::msg::ControlCommand>("/mpc_nav/control_command", rclcpp::QoS(10).reliable());
      opti_path_pub_          = create_publisher<nav_msgs::msg::Path>(OPTI_PATH_TOPIC, rclcpp::QoS(10).reliable());
      sample_path_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(SAMPLE_PATH_TOPIC, rclcpp::QoS(10));
      solve_time_pub_         = create_publisher<std_msgs::msg::Float32>("/mpc_nav/solve_time", rclcpp::QoS(10));
      steering_angle_pub_     = create_publisher<std_msgs::msg::Float32>("/mpc_nav/steering_angle", rclcpp::QoS(10));
      nav_status_pub_         = create_publisher<std_msgs::msg::String>("/mpc_nav/nav_status", rclcpp::QoS(5));
      if (USE_3D_MAP) {
        rclcpp::PublisherOptions pub_opts;
        pub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        terrain_cost_map_pub_ =
            create_publisher<nav_msgs::msg::OccupancyGrid>("mpc/terrain_cost_map", rclcpp::QoS(1).transient_local(), pub_opts);
      }
      // dynamic parameter callback (実行中のプランナー切り替えに対応)
      param_cb_handle_ = this->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto& p : params) {
          if (p.get_name() == "mpc_path_planner.planner_type" || p.get_name() == "mpc_path_planning.planner_type") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
              result.successful = false;
              result.reason     = "mpc_path_planner.planner_type must be a string";
              return result;
            }
            const std::string next_type = p.as_string();
            if (!switch_planner(next_type)) {
              result.successful = false;
              result.reason     = "Unsupported planner_type '" + next_type +
                              "'. Available: " + PlannerFactory<DIM_U, DIM_X>::available_planners_str();
              return result;
            }
          }
        }
        return result;
      });
      // subscriber
      if (USE_3D_MAP) {
        auto rebuild_local_terrain = [this]() {
          double cx = x_t_(3), cy = x_t_(4), cz = robot_z_, cyaw = x_t_(5);
          auto map_to_base = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
          if (map_to_base) {
            const auto& tf = map_to_base.value().transform;
            cx             = tf.translation.x;
            cy             = tf.translation.y;
            cz             = tf.translation.z;
            cyaw           = tf2::getYaw(tf.rotation);
          }

          std::shared_ptr<const std::vector<Eigen::Vector3f>> map_pts;
          std::shared_ptr<const std::vector<Eigen::Vector3f>> scan_pts;
          {
            std::lock_guard<std::mutex> lock(cloud_mutex_);
            map_pts  = cached_map_points_;
            scan_pts = cached_scan_points_;
          }
          if ((!map_pts || map_pts->empty()) && (!scan_pts || scan_pts->empty())) return;

          auto terrain_map = std::make_shared<mpc_terrain::TerrainMap25D>(terrain_config_);
          terrain_map->build_from_point_sets(map_pts.get(), scan_pts.get(), cx, cy, cz, cyaw);
          ext::GridMap grid_map = terrain_map->to_grid_map();
          {
            std::lock_guard<std::mutex> lock(planner_mutex_);
            latest_terrain_map_ = terrain_map;
            latest_map_         = grid_map;
            if (planner_) planner_->set_map(grid_map);
          }
          if (terrain_cost_map_pub_ && terrain_cost_map_pub_->get_subscription_count() > 0) {
            terrain_cost_map_pub_->publish(terrain_map->to_occupancy_grid(ros2_utils::make_header(MAP_FRAME, now()), cz));
          }
        };

        auto extract_to_map = [this](const sensor_msgs::msg::PointCloud2& msg) -> std::shared_ptr<std::vector<Eigen::Vector3f>> {
          const std::string src_frame = msg.header.frame_id.empty() ? MAP_FRAME : msg.header.frame_id;
          geometry_msgs::msg::TransformStamped tf_cloud;
          const geometry_msgs::msg::TransformStamped* tf_ptr = nullptr;
          if (src_frame != MAP_FRAME) {
            auto tf_opt = ros2_utils::lookup_transform(tf_buffer_, src_frame, MAP_FRAME);
            if (!tf_opt) {
              logger_->warn("Cannot transform PointCloud2 from {} to {}", src_frame, MAP_FRAME);
              return nullptr;
            }
            tf_cloud = tf_opt.value();
            tf_ptr   = &tf_cloud;
          }
          return std::make_shared<std::vector<Eigen::Vector3f>>(mpc_terrain::TerrainMap25D::extract_points_from_pointcloud2(msg, tf_ptr));
        };

        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            CLOUD_TOPIC, rclcpp::QoS(5).best_effort(),
            [this, extract_to_map, rebuild_local_terrain](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
              const auto now_tp = std::chrono::steady_clock::now();
              if (terrain_update_period_ > 0.0 && last_terrain_build_.time_since_epoch().count() > 0 &&
                  std::chrono::duration<double>(now_tp - last_terrain_build_).count() < terrain_update_period_) {
                return;
              }
              auto pts = extract_to_map(*msg);
              if (!pts) return;
              last_terrain_build_ = now_tp;
              {
                std::lock_guard<std::mutex> lock(cloud_mutex_);
                cached_scan_points_ = std::move(pts);
              }
              rebuild_local_terrain();
            });

        if (!MAP_CLOUD_TOPIC.empty() && MAP_CLOUD_TOPIC != CLOUD_TOPIC) {
          rclcpp::SubscriptionOptions latched_sub_opts;
          latched_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
          map_cloud_sub_                          = create_subscription<sensor_msgs::msg::PointCloud2>(
              MAP_CLOUD_TOPIC, rclcpp::QoS(1).transient_local().reliable(),
              [this, extract_to_map, rebuild_local_terrain](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                auto pts = extract_to_map(*msg);
                if (!pts) return;
                bool first_map = false;
                {
                  std::lock_guard<std::mutex> lock(cloud_mutex_);
                  first_map          = !cached_map_points_;
                  cached_map_points_ = std::move(pts);
                }
                const auto now_tp = std::chrono::steady_clock::now();
                if (first_map || terrain_update_period_ <= 0.0 || last_terrain_build_.time_since_epoch().count() == 0 ||
                    std::chrono::duration<double>(now_tp - last_terrain_build_).count() >= terrain_update_period_) {
                  last_terrain_build_ = now_tp;
                  rebuild_local_terrain();
                }
              },
              latched_sub_opts);
        }
      } else {
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            MAP_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
              ext::GridMap grid_map = ros2_utils::make_gridmap(*msg);
              std::lock_guard<std::mutex> lock(planner_mutex_);
              latest_map_ = grid_map;
              if (planner_) planner_->set_map(grid_map);
            });
      }
      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(ODOM_TOPIC, rclcpp::QoS(10),
                                                               [&](nav_msgs::msg::Odometry::SharedPtr msg) { odom_vel_ = msg->twist.twist; });
      goal_sub_ =
          create_subscription<geometry_msgs::msg::PoseStamped>(TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            geometry_msgs::msg::Pose target_pose = msg->pose;
            if (USE_3D_MAP && std::abs(target_pose.position.z) < 1e-3) {
              if (terrain_config_.aerial_mode) {
                target_pose.position.z = std::max(0.8, robot_z_);
              } else {
                std::shared_ptr<mpc_terrain::TerrainMap25D> tmap;
                {
                  std::lock_guard<std::mutex> lock(planner_mutex_);
                  tmap = latest_terrain_map_;
                }
                double z_ground = 0.0;
                if (tmap && tmap->get_elevation(target_pose.position.x, target_pose.position.y, z_ground)) {
                  target_pose.position.z = z_ground;
                }
              }
            }
            control_params_.target_pose = target_pose;
            x_tar_                      = pose_to_vec6_t(target_pose);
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
              x_tar_            = std::nullopt;
              last_steer_angle_ = 0.0;
              {
                std::lock_guard<std::mutex> lock(planner_mutex_);
                if (planner_) planner_->reset();
              }
              stop_cmd();
              RCLCPP_INFO(get_logger(), "planner reset!");
              nav_status_pub_->publish(ros2_utils::make_string("reset"));
            }
          });
      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/planner/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
            res->success      = true;
            res->message      = "planner stop!";
            x_tar_            = std::nullopt;
            last_steer_angle_ = 0.0;
            {
              std::lock_guard<std::mutex> lock(planner_mutex_);
              if (planner_) planner_->reset();
            }
            stop_cmd();
            RCLCPP_INFO(get_logger(), "planner end!");
            nav_status_pub_->publish(ros2_utils::make_string("end"));
          });
      // timer
      timer_ = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(0.0))) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          stop_cmd();
          return;
        }
        control_params_.control_enabled = false;
        auto map_to_base_link           = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (map_to_base_link) {
          auto transform = map_to_base_link.value().transform;
          x_t_(0)        = odom_vel_.linear.x;
          if (kinematic_model_.is_ackermann()) {
            x_t_(1) = 0.0;
            x_t_(2) = kinematic_model_.estimate_steer_angle(odom_vel_.linear.x, odom_vel_.angular.z, last_steer_angle_);
          } else {
            x_t_(1) = odom_vel_.linear.y;
            x_t_(2) = odom_vel_.angular.z;
          }
          x_t_(3)  = transform.translation.x;
          x_t_(4)  = transform.translation.y;
          robot_z_ = transform.translation.z;
          tf2::Quaternion q(transform.rotation.x, transform.rotation.y, transform.rotation.z, transform.rotation.w);
          double roll = 0.0, pitch = 0.0, yaw = 0.0;
          tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
          x_t_(5)    = yaw;
          cos_pitch_ = USE_3D_MAP ? std::clamp(std::cos(pitch), 0.3, 1.0) : 1.0;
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
        logger_->debug("MAX threads NUM: {}", THREAD_NUM);
        logger_->debug("x_t: {}", eigen_to_string(x_t_.transpose()));
        logger_->debug("x_tar: {}", eigen_to_string(x_tar_.value().transpose()));

        const bool need_sample_markers = (sample_path_marker_pub_->get_subscription_count() > 0);
        const rclcpp::Time stamp       = rclcpp::Clock().now();
        std::vector<control_t> u;
        nav_msgs::msg::Path opti_path_msg;
        std::optional<visualization_msgs::msg::MarkerArray> samples_marker;
        double solve_time = 0.0;
        {
          std::lock_guard<std::mutex> lock(planner_mutex_);
          if (!planner_) return;
          u          = planner_->solve(x_t_, x_tar_.value());
          solve_time = planner_->get_solve_time();
          if (!u.empty()) {
            const auto map_header = ros2_utils::make_header(MAP_FRAME, stamp);
            const double def_z    = USE_3D_MAP ? robot_z_ : 0.1;
            opti_path_msg         = make_nav_path(map_header, planner_->get_opt_path(), latest_terrain_map_.get(), def_z);
            if (need_sample_markers) {
              const auto& sample_path = planner_->get_sample_path();
              const auto& cost        = planner_->get_cost();
              if (!sample_path.empty() && !cost.empty()) {
                samples_marker = make_samples_marker(map_header, sample_path, cost, latest_terrain_map_.get(), USE_3D_MAP ? robot_z_ : 0.0);
              }
            }
          }
        }
        if (u.empty()) return;

        mpc_msgs::msg::ControlCommand cmd;
        cmd.header                      = ros2_utils::make_header(ROBOT_FRAME, stamp);
        control_params_.header          = cmd.header;
        control_params_.control_enabled = true;
        cmd.control_params              = control_params_;
        cmd.optimal_twists              = make_twist_multi_array(cmd.header, u);
        command_pub_->publish(cmd);

        if (kinematic_model_.is_ackermann()) {
          last_steer_angle_ = u[0](2);
          if (steering_angle_pub_) {
            steering_angle_pub_->publish(ros2_utils::make_float32(last_steer_angle_));
          }
        }
        const auto tw0 = kinematic_model_.control_to_twist(u[0]);
        log_.set("u_vx", tw0(0));
        log_.set("u_vy", tw0(1));
        log_.set("u_w", tw0(2));
        solve_time_pub_->publish(ros2_utils::make_float32(solve_time));
        opti_path_pub_->publish(opti_path_msg);
        if (samples_marker) {
          sample_path_marker_pub_->publish(*samples_marker);
        }
        log_.publish();
      });
      if (USE_SUB_GOAL) {
        sub_goal_end_srv_       = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end");
        global_planner_end_srv_ = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/global_path_planning/end");
      }
    }

    ~MPCPathPlanning() { stop_cmd(); }

  private:
    int THREAD_NUM;
    // param
    bool HOLONOMIC;
    std::string PLANNER_TYPE;
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD;
    double lpf_xy_gain_;
    double lpf_theta_gain_;
    bool USE_SUB_GOAL;
    bool USE_3D_MAP  = false;
    double robot_z_          = 0.0;
    double cos_pitch_        = 1.0;
    double last_steer_angle_ = 0.0;
    KinematicModel<double> kinematic_model_;
    mpc_terrain::TerrainMapConfig terrain_config_;
    mpc_navigation::param_t<DIM_U, DIM_X> mpc_param_;
    std::array<double, DIM_U> min_vel_;
    std::array<double, DIM_U> max_vel_;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // parameter callback
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    std::mutex cloud_mutex_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_map_points_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_scan_points_;
    double terrain_update_period_ = 0.2;
    std::chrono::steady_clock::time_point last_terrain_build_{};
    // publisher
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr opti_path_pub_;
    rclcpp::Publisher<mpc_msgs::msg::ControlCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr solve_time_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steering_angle_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr sample_path_marker_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_cost_map_pub_;
    // service
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // client
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr sub_goal_end_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr global_planner_end_srv_;
    // vel
    geometry_msgs::msg::Twist odom_vel_;
    // planner
    mpc_msgs::msg::ControlParams control_params_;
    std::optional<state_t> x_tar_;
    state_t x_t_;
    std::optional<ext::GridMap> latest_map_;
    std::shared_ptr<mpc_terrain::TerrainMap25D> latest_terrain_map_;
    BasePathPlanner<DIM_U, DIM_X>::DynamicsFn dyn_fn_;
    BasePathPlanner<DIM_U, DIM_X>::DynamicsJacFn dyn_jac_fn_;
    std::mutex planner_mutex_;
    std::shared_ptr<mpc_navigation::BasePathPlanner<DIM_U, DIM_X>> planner_;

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

    bool switch_planner(const std::string& planner_type) {
      if (!PlannerFactory<DIM_U, DIM_X>::is_supported(planner_type)) {
        RCLCPP_ERROR(get_logger(), "Unsupported planner_type: '%s'. Available planners: [%s]", planner_type.c_str(),
                     PlannerFactory<DIM_U, DIM_X>::available_planners_str().c_str());
        return false;
      }

      auto new_planner = PlannerFactory<DIM_U, DIM_X>::create(planner_type, mpc_param_, dyn_fn_);
      new_planner->set_u_limit(min_vel_, max_vel_);
      if (dyn_jac_fn_) {
        new_planner->set_dynamics_jacobian(dyn_jac_fn_);
      }

      {
        std::lock_guard<std::mutex> lock(planner_mutex_);
        if (latest_map_) {
          new_planner->set_map(latest_map_.value());
        }
        planner_     = std::move(new_planner);
        PLANNER_TYPE = planner_type;
      }

      clear_samples_marker();
      RCLCPP_INFO(get_logger(), "Active planner: %s", planner_type.c_str());
      return true;
    }

    void clear_samples_marker() {
      if (!sample_path_marker_pub_) return;
      visualization_msgs::msg::MarkerArray markers;
      visualization_msgs::msg::Marker marker;
      marker.header = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
      marker.ns     = "sample_path";
      marker.action = visualization_msgs::msg::Marker::DELETEALL;
      markers.markers.push_back(marker);
      sample_path_marker_pub_->publish(markers);
    }

    // kinematic model (DiffDrive / Holonomic / Ackermann)
    state_t f(const state_t& x_s, const control_t& u_s, double dt) const { return kinematic_model_.step(x_s, u_s, dt, cos_pitch_); }

    // kinematic model の解析ヤコビアン (iLQR での数値微分を不要化)
    void f_jacobian(const state_t& x_s, const control_t& u_s, double dt, BasePathPlanner<DIM_U, DIM_X>::FxMat& fx,
                    BasePathPlanner<DIM_U, DIM_X>::FuMat& fu) const {
      kinematic_model_.jacobian(x_s, u_s, dt, fx, fu, cos_pitch_);
    }

    // utility
    void stop_cmd() {
      if (!command_pub_) return;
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
      if (!USE_SUB_GOAL || !sub_goal_end_srv_ || !sub_goal_end_srv_->service_is_ready()) return;
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = sub_goal_end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }

    void global_planner_end() {
      if (!USE_SUB_GOAL || !global_planner_end_srv_ || !global_planner_end_srv_->service_is_ready()) return;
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
        const auto tw                = kinematic_model_.control_to_twist(u[i]);
        twists.at(i).header          = header;
        twists.at(i).twist.linear.x  = tw(0);
        twists.at(i).twist.linear.y  = tw(1);
        twists.at(i).twist.angular.z = tw(2);
      }
      twist_multi_array.twists = twists;
      return twist_multi_array;
    }

    nav_msgs::msg::Path make_nav_path(const std_msgs::msg::Header& header, const std::vector<state_t>& path,
                                      const mpc_terrain::TerrainMap25D* terrain_map = nullptr, double default_z = 0.1) {
      nav_msgs::msg::Path ppath;
      ppath.header = header;
      std::vector<geometry_msgs::msg::PoseStamped> poses(path.size());
      for (int i = 0; i < (int)path.size(); i++) {
        poses.at(i).header = header;
        double z           = default_z;
        double pitch       = 0.0;
        const double yaw   = path[i](5);
        if (terrain_map && !terrain_map->empty()) {
          terrain_map->get_elevation(path[i](3), path[i](4), z);
          double dz_dx = 0.0, dz_dy = 0.0;
          if (terrain_map->get_gradient(path[i](3), path[i](4), dz_dx, dz_dy)) {
            pitch = -std::atan2(dz_dx * std::cos(yaw) + dz_dy * std::sin(yaw), 1.0);
          }
        }
        geometry_msgs::msg::Pose pose;
        pose.position.x = path[i](3);
        pose.position.y = path[i](4);
        pose.position.z = z;
        tf2::Quaternion q;
        q.setRPY(0.0, pitch, yaw);
        pose.orientation = tf2::toMsg(q);
        poses.at(i).pose = pose;
      }
      ppath.poses = poses;
      return ppath;
    }

    visualization_msgs::msg::MarkerArray make_samples_marker(const std_msgs::msg::Header& header,
                                                             const std::vector<std::vector<state_t>>& sample_path, const std::vector<double>& cost,
                                                             const mpc_terrain::TerrainMap25D* terrain_map = nullptr, double default_z = 0.0) {
      double max_cost = *std::max_element(cost.begin(), cost.end());
      double min_cost = *std::min_element(cost.begin(), cost.end());
      visualization_msgs::msg::MarkerArray markers;
      size_t sample_num = sample_path.size();
      markers.markers.reserve(sample_num);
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
        marker.points.reserve(path_num);
        for (int j = 0; j < (int)path_num; j++) {
          geometry_msgs::msg::Point p;
          p.x      = sample_path[i][j](3);
          p.y      = sample_path[i][j](4);
          double z = default_z;
          if (terrain_map && !terrain_map->empty()) {
            terrain_map->get_elevation(p.x, p.y, z);
          }
          p.z = z;
          marker.points.push_back(p);
        }
        markers.markers.push_back(marker);
      }
      return markers;
    }
  };
} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::MPCPathPlanning)
