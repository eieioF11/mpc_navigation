#pragma once
// std
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
// OpenMP
#include <omp.h>
// casadi
#include "casadi/casadi.hpp"
// eigen
#include <Eigen/Dense>

#include "common_utils/common_utils.hpp"

#include "param.hpp"
#include "subjects.hpp"
#include "utility.hpp"

namespace MPC {

  /*
      void init_parameter(casadi::Opti &opti) {}
      void add_cost_function(casadi::MX &cost, const casadi::MX &X, const casadi::MX &U) {}
      void add_constraints(casadi::Opti &opti, const casadi::MX &X, const casadi::MX &U) {}
      void set_user_param(casadi::Opti &opti) {}
  */
  class MPCPathPlanner {
  private:
    typedef vec3_t control_t;
    typedef vec6_t state_t;

    const param_t param_;

    // model
    casadi::Function kinematics_model_;
    // opti path
    std::vector<control_t> u_;
    std::vector<state_t> opt_path_;
    // mpc initial path
    std::vector<state_t> init_path_;
    // grid path
    std::optional<std::vector<state_t>> global_path_;
    double step_;
    double path_len_;
    bool get_global_path_ = false;
    // ユーザー定義パラメータ,コスト,制約
    bool set_user_functions_ = false;
    std::function<void(casadi::Opti&)> init_parameter_;
    std::function<void(casadi::MX&, const casadi::MX&, const casadi::MX&)> add_cost_function_;
    std::function<void(casadi::Opti&, const casadi::MX&, const casadi::MX&)> add_constraints_;
    std::function<void(casadi::Opti&)> set_user_param_;

    bool is_valid_ = false;
    casadi::Opti opti_;

    // 最適化変数
    casadi::MX U, X;
    casadi::MX curr_state_, X_target_, X_ref_;
    casadi::MX state_error_;

    // 最適化結果
    casadi::DM x_sol_, u_sol_, x_init_;
    std::optional<casadi::DM> lam_g0_;

    // 重み
    casadi::DM Q, Q_final, Q_ref, R, R_d;

    state_t latest_gpl_pos_;
    state_t latest_target_pos_;
    int latest_solver_iter_count_ = -1;

    double inv_dt_, inv_T_;
    // debug
    double solve_time_;

  public:
    static inline casadi::Dict default_solver_option() {
      return {
          {"ipopt.sb", "yes"}, {"ipopt.max_iter", 500}, {"ipopt.print_level", 0}, {"print_time", false}, {"ipopt.warm_start_init_point", "yes"},
      };
    }
    MPCPathPlanner(const param_t& param, casadi::Function kinematics_model) : param_(param) {}
    /**
     * @brief global pathを設定
     * @param path std::vector<state_t>
     */
    void set_global_path(std::vector<state_t>& path) {
      global_path_ = path;
      // double path_len = path.length();
      // if (path_len == -1) {
      //   std::cerr << "[ERROR]path has few points" << std::endl;
      //   get_grid_path_ = false;
      //   return;
      // }
      // grid_path_     = std::move(path);
      // path_len_      = path_len;
      get_global_path_ = true;
    }
    /**
     * @brief ユーザー定義のパラメータ、コスト、制約関数を設定
     * @param init_parameter std::function<void(casadi::Opti&)>
     * @param add_cost_function std::function<void(casadi::MX&, const casadi::MX&, const casadi::MX&)>
     * @param add_constraints std::function<void(casadi::Opti&, const casadi::MX&, const casadi::MX&)>
     * @param set_user_param std::function<void(casadi::Opti&)>
     */
    void set_user_function(const std::function<void(casadi::Opti&)>& init_parameter,
                           const std::function<void(casadi::MX&, const casadi::MX&, const casadi::MX&)>& add_cost_function,
                           const std::function<void(casadi::Opti&, const casadi::MX&, const casadi::MX&)>& add_constraints,
                           const std::function<void(casadi::Opti&)>& set_user_param) {
      init_parameter_     = init_parameter;
      add_cost_function_  = add_cost_function;
      add_constraints_    = add_constraints;
      set_user_param_     = set_user_param;
      set_user_functions_ = true;
    }
    //     void set_grid_path(Pathd& path) {
    //       double path_len = path.length();
    //       if (path_len==-1)
    //       {
    //         std::cerr << "[ERROR]path has few points" << std::endl;
    //         get_grid_path_ = false;
    //         return;
    //       }
    //       grid_path_     = std::move(path);
    //       path_len_ = path_len;
    //       get_grid_path_ = true;
    //     }
    //     void set_kinematics_model(casadi::Function kinematics_model, bool holonomic = true) {
    //       kinematics_model_ = kinematics_model;
    //       HOLONOMIC         = holonomic;
    //     }

    /**
     * @brief 最適化ソルバーの初期化
     */
    void init_solver() {
      using namespace common_utils;
      using namespace casadi;
      using Sl = casadi::Slice;

      // 最適化変数、パラメータ
      u_sol_       = native_DM::zeros(3, param_.T);
      x_sol_       = native_DM::zeros(6, param_.T + 1);
      x_init_      = native_DM::zeros(x_sol_.size());
      U            = opti_.variable(3, param_.T);
      X            = opti_.variable(6, param_.T + 1);
      X_target_    = opti_.parameter(6, 1);
      X_ref_       = opti_.parameter(6, param_.T + 1); // 初期値経路
      curr_state_  = opti_.parameter(6, 1);
      state_error_ = opti_.parameter(6, 1);

      if (set_user_functions_) init_parameter_(opti_); // ユーザー定義パラメータ

      // 重み
      DM R_vec       = DM::zeros(3);
      DM R_d_vec     = DM::zeros(3);
      DM Q_vec       = DM::zeros(6);
      DM Q_final_vec = DM::zeros(6);
      DM Q_ref_vec   = DM::zeros(6);
      std::copy(param_.control_weight.data(), param_.control_weight.data() + param_.control_weight.size(), R_vec.ptr());
      std::copy(param_.diff_control_weight.data(), param_.diff_control_weight.data() + param_.diff_control_weight.size(), R_d_vec.ptr());
      std::copy(param_.state_weight.data(), param_.state_weight.data() + param_.state_weight.size(), Q_vec.ptr());
      std::copy(param_.final_state_weight.data(), param_.final_state_weight.data() + param_.final_state_weight.size(), Q_final_vec.ptr());
      std::copy(param_.ref_state_weight.data(), param_.ref_state_weight.data() + param_.ref_state_weight.size(), Q_ref_vec.ptr());
      Q       = DM::diag(Q_vec);
      Q_final = DM::diag(Q_final_vec);
      Q_ref   = DM::diag(Q_ref_vec);
      R       = DM::diag(R_vec);
      R_d     = DM::diag(R_d_vec);

      // 評価関数
      MX obj = MX::zeros(1);
      for (size_t i = 0; i < param_.T; ++i) {
        // 状態量エラーのコスト
        auto delta_x = X(Sl(), i + 1) - X_target_;
        obj += 0.5 * MX::mtimes(MX::mtimes(delta_x.T(), Q), delta_x); // MX::mtimes(A,B) 行列Aと行列Bの乗算
        // 制御量変化率のコスト
        if (i < param_.T - 1) {
          auto delta_u = U(Sl(), i + 1) - U(Sl(), i);
          obj += 0.5 * MX::mtimes(MX::mtimes(delta_u.T(), R_d), delta_u);
        }
        // 制御量コスト
        obj += 0.5 * MX::mtimes(MX::mtimes(U(Sl(), i).T(), R), U(Sl(), i));
        // 初期経路のエラーコスト
        auto delta_x_ref = X(Sl(), i + 1) - X_ref_(Sl(), i + 1);
        obj += 0.5 * MX::mtimes(MX::mtimes(delta_x_ref.T(), Q_ref), delta_x_ref);
      }
      // 最終状態量エラーのコスト
      auto delta_x_final = X(Sl(), param_.T) - X_target_;
      obj += 0.5 * MX::mtimes(MX::mtimes(delta_x_final.T(), Q_final), delta_x_final);

      // ユーザー定義評価関数のコスト
      if (set_user_functions_) add_cost_function_(obj, X, U);
      opti_.minimize(obj);

      // 制約
      opti_.subject_to(X(Sl(), 0) == curr_state_); // 初期状態
      for (size_t i = 0; i < param_.T; ++i) {
        // 対象が従う運動モデルを登録
        opti_.subject_to(X(Sl(), i + 1) == kinematics_model_(std::vector<MX>{X(Sl(), i), U(Sl(), i)}).at(0));

        // 位置制約
        auto diff_pos = X(Sl(3, 5), i + 1) - X_ref_(Sl(3, 5), i + 1);
        opti_.subject_to(sumsqr(diff_pos) <= square(param_.pos_error));

        // 加速度制約
        const double max_vel_diff_sqr = std::pow(param_.max_acc * param_.dt, 2);
        auto diff_vel                 = X(Sl(0, 2), i + 1) - X(Sl(0, 2), i);
        opti_.subject_to(sumsqr(diff_vel) <= max_vel_diff_sqr);
        auto diff_angular = X(2, i + 1) - X(2, i);
        opti_.subject_to(-param_.max_angular_acc * param_.dt <= diff_angular <= param_.max_angular_acc * param_.dt);

        // 速度制約
        auto diff_xy = X(Sl(3, 5), i + 1) - X(Sl(3, 5), i);
        opti_.subject_to(-param_.max_vel * param_.dt <= diff_xy(Sl(0)) <= param_.max_vel * param_.dt);
        opti_.subject_to(-param_.max_vel * param_.dt <= diff_xy(Sl(1)) <= param_.max_vel * param_.dt);
        auto diff_yaw = X(5, i + 1) - X(5, i);
        opti_.subject_to(-param_.max_angular * param_.dt <= diff_yaw <= param_.max_angular * param_.dt);

        opti_.subject_to(abs(U(Sl(0), i)) >= param_.min_vel);
        opti_.subject_to(abs(U(Sl(1), i)) >= param_.min_vel);
        opti_.subject_to(abs(U(Sl(2), i)) >= param_.min_angular);
        if (!param_.holonomic && param_.forward_only) opti_.subject_to(U(Sl(0), i) >= 0.0);
      }
      // ユーザー定義制約
      if (set_user_functions_) add_constraints_(opti_, X, U);

      // 最適化ソルバを設定
      opti_.solver("ipopt", param_.solver_option);

      inv_dt_          = 1.0 / param_.dt;
      inv_T_           = 1.0 / (param_.T - 1);
      step_            = param_.max_vel * param_.dt;
      get_global_path_ = false;
      init_path_.resize(param_.T);
      opt_path_.resize(param_.T);
      u_.resize(param_.T);
    }
    /**
     * @brief 最適化成功判定
     *
     * @return bool
     */
    bool optimization() { return is_valid_; }

    /**
     * @brief 最適化計算
     *
     * @param x_t 現在の状態
     * @param x_tar 目標地点の状態
     * @return std::vector<control_t> 制御入力
     */
    std::vector<control_t> solve(state_t x_t, state_t x_tar) {
      using namespace casadi;
      using Sl               = casadi::Slice;
      double ts              = omp_get_wtime();
      bool terminal          = false;
      Eigen::Vector2d diff_T = (x_tar - x_t).tail(3).head(2);
      double dist            = diff_T.norm();
      if (dist < param_.terminal_distance) {
        log_info("terminal mode");
        terminal = true;
      } else {
        // if (!param_.holonomic) x_tar(5) = std::atan2(diff_T(1), diff_T(0)); // 終端まではゴール方向を向くようにする
      }
      log_info("target angle:%f", x_tar(5));
      // 角度ノーマライズ
      double current_theta = x_t(5);
      double target_theta  = x_tar(5);
      if (is_valid_) {
        auto tmp_theta = static_cast<std::vector<double>>(x_sol_(5, 0));
        current_theta  = tmp_theta[0] + common_utils::normalize_angle(current_theta - tmp_theta[0]);
      } else
        current_theta = common_utils::normalize_angle(current_theta);
      target_theta = current_theta + common_utils::normalize_angle(target_theta - current_theta);
      // 初期状態
      DM curr_v         = set_value(Eigen::VectorXd(x_t.head(3))); // 先頭から3つの要素を取得
      DM curr_p         = set_value(Eigen::VectorXd(x_t.tail(3))); // 末尾から3つの要素を取得
      DM dm_curr_state_ = DM::vertcat({curr_v, curr_p});
      DM dm_X_target    = DM::zeros(DIM_X, 1);
      set_value(dm_X_target, std::vector<double>{x_tar(3), x_tar(4), x_tar(5)}, 3);
      // 現在の状態セット
      opti_.set_value(curr_state_, dm_curr_state_);
      // 目標値セット
      opti_.set_value(X_target_, dm_X_target);
      // user paramのセット
      if (set_user_functions_) set_user_param_(opti_);
      // 解の初期値
      x_init_ = DM::zeros(x_init_.size());
      // warm start 判定
      double diff_latest_gpl_norm = (x_t - latest_gpl_pos_).tail(3).head(2).norm();
      double diff_target_norm     = (x_tar - latest_target_pos_).tail(3).head(2).norm();
      log_info("diff_latest_gpl_norm:%f", diff_latest_gpl_norm);
      log_info("diff_target_norm:%f", diff_target_norm);

      if (is_valid_ && diff_target_norm < param_.warm_start_latest_target_norm && diff_latest_gpl_norm < param_.warm_start_latest_gpl_norm &&
          !get_global_path_) {
        log_info("warm start");
        // warm start :前回の求解によるアルゴリズム固有のデータを保存して、求解ごとに行われる高コストな初期化の回避
        opti_.set_initial(U, u_sol_);
        opti_.set_initial(X, x_sol_);
      } else {
        double t2         = omp_get_wtime();
        latest_gpl_pos_   = x_t;
        DM u_init         = DM::zeros(U.size());
        x_init_(Sl(), 0)  = dm_curr_state_;
        DM dm_X_ref       = DM::zeros(6, param_.T + 1);
        dm_X_ref(Sl(), 0) = dm_curr_state_;
        // Grid Path の現在位置に近い点を探索
        size_t start_index = 0;
        // if (global_path_) {
        //   if (grid_path_.value().points.size() < 2)
        //     grid_path_ = std::nullopt;
        //   else
        //     start_index = grid_path_.value().get_nearest_point_index(start.pose.position.to_vector2());
        // }
        for (size_t t = 0; t < param_.T; ++t) {
          if (global_path_) {
            //   // グリッドパスプランニングによる初期値設定
            //   double glen      = (step_ * (start_index + i));
            //   double next_glen = (step_ * (start_index + i + 1));
            //   if (glen > path_len_) glen = path_len_;
            //   if (next_glen > path_len_) next_glen = path_len_;
            //   Vector2d lerp_p = grid_path_.value().lerp(glen);
            //   DM pos          = set_value(Vector3d{lerp_p.x, lerp_p.y, current_theta});
            //   DM vel          = (pos - x_init_(Sl(3, 6), i)) * inv_dt_;
            //   if (param_.holonomic) {
            //     u_init(Sl(), i) = vel;
            //   } else {
            //     vel(0)          = (double)sqrt(vel(0) * vel(0) + vel(1) * vel(1));
            //     vel(1)          = 0.0;
            //     u_init(Sl(), i) = vel;
            //   }
            //   x_init_(Sl(), i + 1) = DM::vertcat({vel, pos});
            //   if (!terminal) {
            //     Vector2d next_lerp_p = grid_path_.value().lerp(next_glen);
            //     if (!param_.holonomic && param_.forward_only)
            //       pos(2) = (next_lerp_p - lerp_p).angle();
            //     else {
            //       double f_diff_angle      = (next_lerp_p - lerp_p).angle();
            //       double b_diff_angle      = (lerp_p - next_lerp_p).angle();
            //       double f_curr_diff_angle = std::abs(Angle(f_diff_angle - current_theta));
            //       double b_curr_diff_angle = std::abs(Angle(b_diff_angle - current_theta));
            //       pos(2)                   = (f_curr_diff_angle < b_curr_diff_angle) ? f_diff_angle : b_diff_angle;
            //     }
            //     dm_X_ref(Sl(), i + 1) = DM::vertcat({vel, pos});
            //   } else
            //     dm_X_ref(Sl(), i + 1) = dm_X_target;
            //   init_path_.points[i] = pathpoint_cast(lerp_p, start.pose.position.z);
            //   init_path_.points[i].pose.orientation.set_rpy(0.0, 0.0, (double)pos(2));
            //   init_path_.points[i].velocity.linear  = {(double)vel(0), (double)vel(1), 0.0};
            //   init_path_.points[i].velocity.angular = {0.0, 0.0, (double)vel(2)};
          } else {
            // 線形補間による初期値設定
            u_init(Sl(), t)                    = DM::zeros(3);
            x_init_(Sl(), t + 1)               = dm_curr_state_ + (dm_X_target - dm_curr_state_) * ((double)t * inv_T_);
            dm_X_ref(Sl(), t + 1)              = (!terminal) ? x_init_(Sl(), t + 1) : dm_X_target;
            state_t init_state;
            init_state(0) = (double)x_init_(Sl(0), t + 1);
            init_state(1) = (double)x_init_(Sl(1), t + 1);
            init_state(2) = (double)x_init_(Sl(2), t + 1);
            init_state(3) = (double)x_init_(Sl(3), t + 1);
            init_state(4) = (double)x_init_(Sl(4), t + 1);
            init_state(5) = (double)x_init_(Sl(5), t + 1);
            init_path_[t] = init_state;
          }
        }
        opti_.set_initial(U, u_init);
        opti_.set_initial(X, x_init_);
        // 初期経路セット
        opti_.set_value(X_ref_, dm_X_ref);
        log_info("initial:%f[s]", omp_get_wtime() - t2);
      }
      // latest_target set
      latest_target_pos_ = x_tar;
      get_global_path_     = false;
      // ラグランジュ乗数の初期推定解セット
      if (lam_g0_) opti_.set_initial(opti_.lam_g(), lam_g0_.value());
      is_valid_ = false;
      // 最適化
      log_info("Start of optimization");
      try {
        auto sol    = std::make_unique<casadi::OptiSol>(opti_.solve());
        solve_time_ = omp_get_wtime() - ts;

        auto dict                 = sol->stats();
        latest_solver_iter_count_ = dict["iter_count"];
        u_sol_                    = sol->value(U);
        x_sol_                    = sol->value(X);
        lam_g0_                   = sol->value(opti_.lam_g()); // ラグランジュ乗数の初期推定解
        size_t x_sol_size2        = x_sol_.size2() - 1;
        for (size_t i = 0; i < x_sol_size2; ++i) {
          control_t opti_u;
          opti_u << static_cast<double>(x_sol_(Sl(0), i + 1)), static_cast<double>(x_sol_(Sl(1), i + 1)), static_cast<double>(x_sol_(Sl(2), i + 1));
          state_t opti_x;
          opti_x(0)    = opti_u(0);
          opti_x(1)    = opti_u(1);
          opti_x(2)    = opti_u(2);
          opti_x(3)    = static_cast<double>(x_sol_(Sl(3), i + 1));
          opti_x(4)    = static_cast<double>(x_sol_(Sl(4), i + 1));
          opti_x(5)    = static_cast<double>(x_sol_(Sl(5), i + 1));
          u_[i]        = opti_u;
          opt_path_[i] = opti_x;
        }
        log_info("[INFO] Optimization Success! time:%f[s]", solve_time_);
        is_valid_ = true;
        return u_;
      } catch (std::exception& ex) {
        std::cerr << "[ERROR]" << ex.what() << std::endl;
      }
      return u_;
    }
    /**
     * @brief 計算時間の取得
     *
     * @return double 計算時間
     */
    double get_solve_time() { return solve_time_; }
    /**
     * @brief 最適経路の取得
     *
     * @return std::vector<state_t> 最適経路
     */
    std::vector<state_t> get_opt_path() { return opt_path_; }
    //     void reset() {
    //       grid_path_     = std::nullopt;
    //       lam_g0_        = std::nullopt;
    //       is_valid_      = false;
    //       get_grid_path_ = false;
    //     }

    //     virtual Pathd path_planning(const PathPointd& start, const PathPointd& end) {
    //       using namespace casadi;
    //       using Sl = casadi::Slice;
    //       double t1 = timer_();
    //       // Pathd path;
    //       bool terminal = false;
    //       if ((start.pose.position - end.pose.position).norm() < param_.terminal_range) {
    // #if defined(PLANNER_DEBUG_OUTPUT)
    //         std::cout << "[INFO] terminal mode" << std::endl;
    // #endif
    //         terminal = true;
    //       }
    //       // 角度ノーマライズ
    //       double current_theta = start.pose.orientation.get_rpy().z;
    //       double target_theta  = end.pose.orientation.get_rpy().z;
    //       if (is_valid_) {
    //         auto tmp_theta = static_cast<std::vector<double>>(x_sol_(5, 0));
    //         current_theta  = tmp_theta[0] + Angle(current_theta - tmp_theta[0]);
    //       } else
    //         current_theta = Angle(current_theta);
    //       target_theta = current_theta + Angle(target_theta - current_theta);
    //       // 初期状態
    //       DM curr_v         = set_value(std::vector<double>{start.velocity.linear.x, start.velocity.linear.y, start.velocity.angular.z});
    //       DM curr_p         = set_value(std::vector<double>{start.pose.position.x, start.pose.position.y, current_theta});
    //       DM dm_curr_state_ = DM::vertcat({curr_v, curr_p});
    //       DM dm_X_target    = DM::zeros(6, 1);
    //       set_value(dm_X_target, std::vector<double>{end.pose.position.x, end.pose.position.y, target_theta}, 3);
    //       // 現在の状態セット
    //       opti_.set_value(curr_state_, dm_curr_state_);
    //       // 目標値セット
    //       opti_.set_value(X_target_, dm_X_target);
    //       // user paramのセット
    //       if (set_user_functions_) set_user_param_(opti_);
    //       // 解の初期値
    //       x_init_ = DM::zeros(x_init_.size());
    //       // warm start 判定
    //       double diff_latest_gpl_norm = (start.pose.position - latest_gpl_pos_).norm();
    //       double diff_target_norm     = (end.pose.position - latest_target_pos_).norm();
    // #if defined(PLANNER_DEBUG_OUTPUT)
    //       std::cout << "[INFO] diff_latest_gpl_norm:" << diff_latest_gpl_norm << std::endl;
    //       std::cout << "[INFO] diff_target_norm:" << diff_target_norm << std::endl;
    // #endif
    //       if (is_valid_ && diff_target_norm < param_.warm_start_latest_target_norm && diff_latest_gpl_norm < param_.warm_start_latest_gpl_norm &&
    //           !get_grid_path_) {
    // #if defined(PLANNER_DEBUG_OUTPUT)
    //         std::cout << "[INFO] warm start" << std::endl;
    // #endif
    //         // warm start :前回の求解によるアルゴリズム固有のデータを保存して、求解ごとに行われる高コストな初期化の回避
    //         opti_.set_initial(U, u_sol_);
    //         opti_.set_initial(X, x_sol_);
    //       } else {
    //         double t2         = timer_();
    //         latest_gpl_pos_   = start.pose.position;
    //         DM u_init         = DM::zeros(U.size());
    //         x_init_(Sl(), 0)   =dm_curr_state_;
    //         DM dm_X_ref       = DM::zeros(6, param_.horizon + 1);
    //         dm_X_ref(Sl(), 0) = dm_curr_state_;
    //         // Grid Path の現在位置に近い点を探索
    //         size_t start_index = 0;
    //         if (grid_path_) {
    //           if (grid_path_.value().points.size() < 2)
    //             grid_path_ = std::nullopt;
    //           else
    //             start_index = grid_path_.value().get_nearest_point_index(start.pose.position.to_vector2());
    //         }
    //         for (size_t i = 0; i < param_.horizon; ++i) {
    //           if (grid_path_) {
    //             // グリッドパスプランニングによる初期値設定
    //             double glen      = (step_ * (start_index + i));
    //             double next_glen = (step_ * (start_index + i + 1));
    //             if (glen > path_len_) glen = path_len_;
    //             if (next_glen > path_len_) next_glen = path_len_;
    //             Vector2d lerp_p = grid_path_.value().lerp(glen);
    //             DM pos          = set_value(Vector3d{lerp_p.x, lerp_p.y, current_theta});
    //             DM vel          = (pos - x_init_(Sl(3, 6), i)) * inv_dt_;
    //             if (HOLONOMIC) {
    //               u_init(Sl(), i)    = vel;
    //             } else {
    //               vel(0) = (double)sqrt(vel(0) * vel(0) + vel(1) * vel(1));
    //               vel(1) = 0.0;
    //               u_init(Sl(), i) = vel;
    //             }
    //             x_init_(Sl(), i + 1) = DM::vertcat({vel, pos});
    //             if (!terminal) {
    //               Vector2d next_lerp_p = grid_path_.value().lerp(next_glen);
    //               if (!HOLONOMIC && param_.forward_only)
    //                 pos(2) = (next_lerp_p - lerp_p).angle();
    //               else {
    //                 double f_diff_angle      = (next_lerp_p - lerp_p).angle();
    //                 double b_diff_angle      = (lerp_p - next_lerp_p).angle();
    //                 double f_curr_diff_angle = std::abs(Angle(f_diff_angle - current_theta));
    //                 double b_curr_diff_angle = std::abs(Angle(b_diff_angle - current_theta));
    //                 pos(2)               = (f_curr_diff_angle < b_curr_diff_angle) ? f_diff_angle : b_diff_angle;
    //               }
    //               dm_X_ref(Sl(), i + 1) = DM::vertcat({vel, pos});
    //             } else
    //               dm_X_ref(Sl(), i + 1) = dm_X_target;
    //             init_path_.points[i] = pathpoint_cast(lerp_p, start.pose.position.z);
    //             init_path_.points[i].pose.orientation.set_rpy(0.0, 0.0, (double)pos(2));
    //             init_path_.points[i].velocity.linear  = {(double)vel(0), (double)vel(1), 0.0};
    //             init_path_.points[i].velocity.angular = {0.0, 0.0, (double)vel(2)};
    //           } else {
    //             // 線形補間による初期値設定
    //             u_init(Sl(), i)                    = DM::zeros(3);
    //             x_init_(Sl(), i + 1)               = dm_curr_state_ + (dm_X_target - dm_curr_state_) * ((double)i * inv_horizon_);
    //             dm_X_ref(Sl(), i + 1)              = (!terminal) ? x_init_(Sl(), i + 1) : dm_X_target;
    //             init_path_.points[i].pose.position = {(double)x_init_(Sl(3), i + 1), (double)x_init_(Sl(4), i + 1), start.pose.position.z};
    //             init_path_.points[i].pose.orientation.set_rpy(0.0, 0.0, (double)x_init_(Sl(5), i + 1));
    //             init_path_.points[i].velocity.linear  = {(double)x_init_(Sl(0), i + 1), (double)x_init_(Sl(1), i + 1), 0.0};
    //             init_path_.points[i].velocity.angular = {0.0, 0.0, (double)x_init_(Sl(2), i + 1)};
    //           }
    //         }
    //         opti_.set_initial(U, u_init);
    //         opti_.set_initial(X, x_init_);
    //         // 初期経路セット
    //         opti_.set_value(X_ref_, dm_X_ref);
    // #if defined(PLANNER_DEBUG_OUTPUT)
    //         std::cout << "[INFO] initial:" << timer_() - t2 << "[s]" << std::endl;
    // #endif
    //       }
    //       // latest_target set
    //       latest_target_pos_ = end.pose.position;
    //       get_grid_path_     = false;
    //       // ラグランジュ乗数の初期推定解セット
    //       if (lam_g0_) opti_.set_initial(opti_.lam_g(), lam_g0_.value());
    //       is_valid_ = false;
    //       // 最適化
    // #if defined(PLANNER_DEBUG_OUTPUT)
    //       std::cout << "[INFO] Start of optimization" << std::endl;
    // #endif
    //       try {
    //         auto sol    = std::make_unique<casadi::OptiSol>(opti_.solve());
    //         solve_time_ = timer_() - t1;

    //         auto dict                 = sol->stats();
    //         latest_solver_iter_count_ = dict["iter_count"];
    //         double t4   = timer_();
    //         u_sol_  = sol->value(U);
    //         x_sol_  = sol->value(X);
    //         lam_g0_ = sol->value(opti_.lam_g()); // ラグランジュ乗数の初期推定解
    //         size_t x_sol_size2 = x_sol_.size2() - 1;
    //         for (size_t i = 0; i < x_sol_size2; ++i) {
    //           PathPointd point;
    //           // 速度
    //           point.velocity.linear.x  = static_cast<double>(x_sol_(Sl(0), i + 1));
    //           point.velocity.linear.y  = static_cast<double>(x_sol_(Sl(1), i + 1));
    //           point.velocity.linear.z  = 0.0;
    //           point.velocity.angular.x = 0.0;
    //           point.velocity.angular.y = 0.0;
    //           point.velocity.angular.z = static_cast<double>(x_sol_(Sl(2), i + 1));
    //           // 位置
    //           point.pose.position.x = static_cast<double>(x_sol_(Sl(3), i + 1));
    //           point.pose.position.y = static_cast<double>(x_sol_(Sl(4), i + 1));
    //           point.pose.position.z = start.pose.position.z;
    //           point.pose.orientation.set_rpy(0.0, 0.0, static_cast<double>(x_sol_(Sl(5), i + 1)));
    //           path_.points[i] = point;
    //         }
    // #if defined(PLANNER_DEBUG_OUTPUT)
    //         std::cout << "[INFO] Optimization Success! time:" << solve_time_ << "[s]" << std::endl;
    // #endif
    //         is_valid_ = true;
    //         return path_;
    //       } catch (std::exception& ex) {
    //         std::cerr << "[ERROR]" << ex.what() << std::endl;
    //       }
    //       return Pathd();
    //     }
    //     // debug関連
    //     void set_timer(const std::function<double()>& t) { timer_ = t; }
    //     casadi::DM& x_solve_value() { return x_sol_; }
    //     casadi::DM& x_init_value() { return x_init_; }
    //     casadi::DM& u_solve_value() { return u_sol_; }
    //     Pathd get_init_path() { return init_path_; }

    // protected:
    // std::function<double()> timer_;
    // // HOLONOMIC
    // bool HOLONOMIC = true;
    // // opti path
    // Pathd path_;
    // // grid path
    // std::optional<Pathd> grid_path_;
    // double step_;
    // double path_len_;
    // bool get_grid_path_ = false;
    // // mpc 初期値
    // Pathd init_path_;
    // // ユーザー定義パラメータ,コスト,制約
    // bool set_user_functions_ = false;
    // std::function<void(casadi::Opti&)> init_parameter_;
    // std::function<void(casadi::MX&, const casadi::MX&, const casadi::MX&)> add_cost_function_;
    // std::function<void(casadi::Opti&, const casadi::MX&, const casadi::MX&)> add_constraints_;
    // std::function<void(casadi::Opti&)> set_user_param_;

    // // 離散化した運動学モデル
    // casadi::Function kinematics_model_;

    // bool is_valid_ = false;
    // casadi::Opti opti_;

    // // 最適化変数
    // casadi::MX U, X;
    // casadi::MX curr_state_, X_target_, X_ref_;
    // casadi::MX state_error_;

    // // 最適化結果
    // casadi::DM x_sol_, u_sol_, x_init_;
    // std::optional<casadi::DM> lam_g0_;

    // // 重み
    // casadi::DM Q, Q_final, Q_ref, R, R_d;

    // Vector3d latest_gpl_pos_;
    // Vector3d latest_target_pos_;
    // int latest_solver_iter_count_ = -1;

    // double inv_dt_, inv_horizon_;
    // // debug
    // double solve_time_;
  };
} // namespace MPC