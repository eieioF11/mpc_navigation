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
#include <vector>
// Eigen
#include <Eigen/Dense>
// casadi
#include "casadi/casadi.hpp"

namespace MPC {
  template <const size_t DIM_U, const size_t DIM_X>
  struct param_t {
    // 離散化情報
    size_t T;
    double dt;
    // 機体スペック
    double min_vel;         // [m/s]
    double min_angular;     // [rad/s]
    double max_vel;         // [m/s]
    double max_angular;     // [rad/s]
    double max_acc;         // [m/s^2]
    double max_angular_acc; // [rad/s^2]
    bool holonomic;         // ホロノーミックモード
    bool forward_only;      // 非ホロノーミックモードのみ有効

    // 重み
    Eigen::Matrix<double, DIM_X, 1> state_weight;
    Eigen::Matrix<double, DIM_X, 1> final_state_weight;
    Eigen::Matrix<double, DIM_U, 1> control_weight;
    Eigen::Matrix<double, DIM_U, 1> diff_control_weight;

    double terminal_distance;
    double pos_error; //[m] 初期経路との差の制限

    // warm start param
    double warm_start_latest_gpl_norm;
    double warm_start_latest_target_norm;

    // 最適化オプション
    casadi::Dict solver_option;
    /*
    Ex. solver_option
        solver_option = {{"ipopt.sb", "yes"},             // コンソールにヘッダを出力しない
                        {"ipopt.linear_solver", "ma27"}, // mumpsは遅い ma27はHSLライブラリ必要
                        {"ipopt.max_iter", 500},
                        {"ipopt.acceptable_tol", 1.0e-6},
                        {"ipopt.compl_inf_tol", 0.0001},
                        //{"ipopt.tol", 1.0e-8},
                        {"ipopt.print_level", 0},
                        {"print_time", false},
                        {"ipopt.warm_start_init_point", "yes"},
                        //{"ipopt.hessian_approximation", "limited-memory"},//使えてない
                        //{"ipopt.fixed_variable_treatment","make_constraint"},
                        {"expand", true}}
    */
  };
} // namespace MPC