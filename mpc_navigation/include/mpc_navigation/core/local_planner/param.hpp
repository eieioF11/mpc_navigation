#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <unordered_map>

#include <Eigen/Dense>

#include "mpc_navigation/core/local_planner/motion_model.hpp"

namespace mpc_nav_core {

  template <const size_t DIM_U>
  struct mppi_param_t {
    size_t K                                  = 500;  // number of samples
    double J                                  = 0.1;  // Sampling from Ancillary Controllers k <= (1-J)*K
    double lambda                             = 1.0;  // temperature parameter
    double alpha                              = 0.2;
    double window_size                        = 70.0;
    bool lambda_auto_tuning                   = true;
    Eigen::Matrix<double, DIM_U, DIM_U> sigma = Eigen::Matrix<double, DIM_U, DIM_U>::Identity(); // disturbance of noise
  };

  struct ilqr_param_t {
    size_t max_iter      = 15;
    double reg_init      = 1e-3;
    double reg_factor    = 10.0;
    double reg_min       = 1e-7;
    double reg_max       = 1e6;
    double cost_tol      = 1e-4;
    double fd_eps        = 1e-6;
    double u_diff_weight = 20.0; // 入力変化率コスト ||u_k - v_k||^2 の重み
    double yaw_stop_tol  = 0.05; // 最終姿勢収束許容誤差 [rad]
  };

  template <const size_t DIM_U, const size_t DIM_X>
  struct param_t {
    // 共通 MPC パラメータ
    size_t T                                = 40;   // time horizon
    double dt                               = 0.01; // control interval
    Eigen::Matrix<double, DIM_X, DIM_X> Q   = Eigen::Matrix<double, DIM_X, DIM_X>::Zero(); // ステージコストの状態量重み
    Eigen::Matrix<double, DIM_U, DIM_U> R   = Eigen::Matrix<double, DIM_U, DIM_U>::Zero(); // ステージコストの入力量重み
    Eigen::Matrix<double, DIM_X, DIM_X> Q_T = Eigen::Matrix<double, DIM_X, DIM_X>::Zero(); // 終端コスト
    double obstacle_cost                    = 2000.0;
    bool use_cost_map                       = true;
    bool holonomic                          = false;
    MotionModelType motion_model            = MotionModelType::DiffDrive;
    double wheelbase                        = 0.54; // Ackermann wheelbase L [m]
    double max_steer_angle                  = 0.58; // Ackermann max steering angle [rad]
    double max_cost_map_value               = 0.7;
    double min_cost_map_value               = 0.5;
    double terminal_distance                = 0.1;
    bool angle_normalization                = true;
    int num_threads                         = 2;

    std::unordered_map<std::string, size_t> vector_map; // map key : vx,vy,vz,x,y,z,roll,pitch,yaw

    /**
     * @brief Look up the state vector index for a named state component
     * @param key Name of the state component (e.g., "x", "y", "yaw")
     * @return Index in the state vector, or static_cast<size_t>(-1) if not found
     */
    size_t index(const std::string& key) const {
      if (vector_map.find(key) != vector_map.end()) return vector_map.at(key);
      return static_cast<size_t>(-1);
    }

    // プランナー固有パラメータ
    mppi_param_t<DIM_U> mppi;
    ilqr_param_t ilqr;
  };

} // namespace mpc_nav_core
