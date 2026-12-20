#pragma once
// std
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdio.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>
// Eigen
#include <Eigen/Dense>

namespace mpc_navigation {
  template <const size_t DIM_U, const size_t DIM_X>
  struct param_t {
    size_t T;      // time horizon
    size_t K;      // number of samples (MPPI)
    double J;      // Sampling from Ancillary Controllers k <= (1-J)*K (MPPI)
    double dt;     // control interval
    double lambda; // temperature parameter (MPPI)
    double alpha;
    double window_size;
    Eigen::Matrix<double, DIM_U, DIM_U> sigma; // disturbance of noise (MPPI)
    Eigen::Matrix<double, DIM_X, DIM_X> Q;     // ステージコストの状態量重み
    Eigen::Matrix<double, DIM_U, DIM_U> R;     // ステージコストの入力量重み
    Eigen::Matrix<double, DIM_X, DIM_X> Q_T;   // 終端コスト
    double obstacle_cost;
    bool use_cost_map;
    bool holonomic;
    double max_cost_map_value;
    double min_cost_map_value;
    double terminal_distance;
    bool angle_normalization;

    // iLQR 用パラメータ（デフォルト値付き）
    size_t ilqr_max_iter   = 15;
    double ilqr_reg_init   = 1e-3;
    double ilqr_reg_factor = 10.0;
    double ilqr_reg_min    = 1e-7;
    double ilqr_reg_max    = 1e6;
    double ilqr_cost_tol   = 1e-4;
    double ilqr_fd_eps     = 1e-6;
    int num_threads        = 2;

    std::unordered_map<std::string, size_t> vector_map; // map key : vx,vy,vz,x,y,z,roll,pitch,yaw
    size_t index(const std::string& key) const {
      if (vector_map.find(key) != vector_map.end()) return vector_map.at(key);
      return static_cast<size_t>(-1);
    }
  };
} // namespace mpc_navigation