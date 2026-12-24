#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

#include <Eigen/Dense>
#include <omp.h>
#include <spdlog/spdlog.h>

#include "base_path_planner.hpp"
#include "common_utils/common_utils.hpp"
#include "param.hpp"

namespace mpc_navigation {

  template <const size_t DIM_U, const size_t DIM_X, typename Scalar = double>
  class iLQRPathPlanner : public BasePathPlanner<DIM_U, DIM_X, Scalar> {
  public:
    using control_t = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::control_t;
    using state_t   = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::state_t;

    using StateMat   = Eigen::Matrix<Scalar, DIM_X, DIM_X>;
    using ControlMat = Eigen::Matrix<Scalar, DIM_U, DIM_U>;
    using GainMat    = Eigen::Matrix<Scalar, DIM_U, DIM_X>;
    using FxMat      = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::FxMat;
    using FuMat      = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::FuMat;
    using LuxMat     = Eigen::Matrix<Scalar, DIM_U, DIM_X>;

    // 運動モデル: f(x, u, dt) -> x_next
    using DynamicsFn = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::DynamicsFn;
    // 解析的ヤコビアン（任意指定。未指定時は数値微分）
    using DynamicsJacFn = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::DynamicsJacFn;
    // 追加/カスタム ステージコスト・終端コスト（任意指定）
    using StageCostFn    = std::function<Scalar(size_t, const state_t&, const control_t&, const state_t&, const std::shared_ptr<ext::GridMap>&)>;
    using TerminalCostFn = std::function<Scalar(const state_t&, const state_t&, const std::shared_ptr<ext::GridMap>&)>;

    iLQRPathPlanner(const param_t<DIM_U, DIM_X>& param, DynamicsFn f, StageCostFn extra_stage_cost = nullptr,
                    TerminalCostFn extra_terminal_cost = nullptr, DynamicsJacFn dynamics_jac = nullptr)
        : param_(param), f_(std::move(f)), extra_stage_cost_(std::move(extra_stage_cost)), extra_terminal_cost_(std::move(extra_terminal_cost)),
          dynamics_jac_(std::move(dynamics_jac)) {
      Q_mat_       = param_.Q.template cast<Scalar>();
      R_mat_       = param_.R.template cast<Scalar>();
      QT_mat_      = param_.Q_T.template cast<Scalar>();
      Q_cur_       = Q_mat_;
      QT_cur_      = QT_mat_;
      Q_diag_      = Q_mat_.diagonal();
      R_diag_      = R_mat_.diagonal();
      QT_diag_     = QT_mat_.diagonal();
      Q_cur_diag_  = Q_diag_;
      QT_cur_diag_ = QT_diag_;
      is_Q_diag_   = is_diagonal_matrix(Q_mat_);
      is_R_diag_   = is_diagonal_matrix(R_mat_);
      is_QT_diag_  = is_diagonal_matrix(QT_mat_);

      obstacle_cost_ = static_cast<Scalar>(param_.obstacle_cost);
      u_diff_weight_ = static_cast<Scalar>(std::max(0.0, param_.ilqr.u_diff_weight));
      wheelbase_     = static_cast<Scalar>(std::max(0.05, param_.wheelbase));
      is_ackermann_  = (param_.motion_model == MotionModelType::Ackermann);
      is_holonomic_  = param_.holonomic || (param_.motion_model == MotionModelType::Holonomic);

      const Scalar inv_wall  = static_cast<Scalar>(1.0) / static_cast<Scalar>(ext::GridMap::WALL_VALUE);
      const Scalar min_v     = static_cast<Scalar>(param_.min_cost_map_value);
      const Scalar max_v     = static_cast<Scalar>(param_.max_cost_map_value);
      const Scalar inv_range = static_cast<Scalar>(1.0) / std::max(static_cast<Scalar>(1e-6), max_v - min_v);
      for (size_t v = 0; v <= 100; ++v) {
        if (param_.use_cost_map) {
          const Scalar obs_raw = static_cast<Scalar>(v) * inv_wall;
          if (obs_raw <= min_v) {
            obs_level_lut_[v] = static_cast<Scalar>(0.0);
          } else if (obs_raw >= max_v) {
            obs_level_lut_[v] = static_cast<Scalar>(1.0);
          } else {
            obs_level_lut_[v] = (obs_raw - min_v) * inv_range;
          }
        } else {
          obs_level_lut_[v] = (static_cast<int>(v) > static_cast<int>(ext::GridMap::WALL_VALUE - 1)) ? static_cast<Scalar>(1.0) : static_cast<Scalar>(0.0);
        }
      }

      non_negative_costs_ = is_Q_diag_ && is_R_diag_ && is_QT_diag_ && (Q_diag_.minCoeff() >= static_cast<Scalar>(0.0)) &&
                            (R_diag_.minCoeff() >= static_cast<Scalar>(0.0)) && (QT_diag_.minCoeff() >= static_cast<Scalar>(0.0)) &&
                            (obstacle_cost_ >= static_cast<Scalar>(0.0));

      VEL_MIN.fill(static_cast<Scalar>(-1.0));
      VEL_MAX.fill(static_cast<Scalar>(1.0));

      x_idx_   = param_.index("x");
      y_idx_   = param_.index("y");
      yaw_idx_ = param_.index("yaw");
      if (x_idx_ == static_cast<size_t>(-1) && DIM_X >= 5) x_idx_ = 3;
      if (y_idx_ == static_cast<size_t>(-1) && DIM_X >= 5) y_idx_ = 4;
      if (yaw_idx_ == static_cast<size_t>(-1) && DIM_X >= 6) yaw_idx_ = 5;

      // 速度状態インデックス（u_k - v_k による厳密な入力変化率コストに使用）
      vel_state_idx_.fill(static_cast<size_t>(-1));
      const std::array<std::string, 3> vel_keys = {"vx", "vy", "w"};
      for (size_t j = 0; j < DIM_U && j < vel_keys.size(); ++j) {
        size_t idx = param_.index(vel_keys[j]);
        if (idx == static_cast<size_t>(-1) && DIM_X >= DIM_U) {
          idx = j;
        }
        if (idx < DIM_X) {
          vel_state_idx_[j] = idx;
        }
      }

      if (param_.angle_normalization) {
        const std::array<std::string, 3> keys = {"roll", "pitch", "yaw"};
        for (const auto& k : keys) {
          const size_t idx = param_.index(k);
          if (idx != static_cast<size_t>(-1) && idx < DIM_X) {
            angle_index_.push_back(idx);
          }
        }
      }

      allocate_buffers(param_.T);
    }

    std::string name() const override { return "ilqr"; }

    void set_u_limit(std::array<Scalar, DIM_U> min, std::array<Scalar, DIM_U> max) override {
      VEL_MIN = min;
      VEL_MAX = max;
    }

    void set_map(const ext::GridMap& map) override {
      map_ = std::make_shared<ext::GridMap>(map);
      estimate_map_resolution();
    }

    void set_nominal_sequence(const std::vector<control_t>& u) override { u_nominal_ = u; }

    void reset() override {
      std::fill(u_bar_.begin(), u_bar_.end(), control_t::Zero());
      std::fill(u_cand_.begin(), u_cand_.end(), control_t::Zero());
      std::fill(opt_path_.begin(), opt_path_.end(), state_t::Zero());
      u_nominal_.clear();
      cost_history_.clear();
      in_terminal_zone_ = false;
      reverse_mode_     = false;
      has_prev_goal_    = false;
    }

    void set_dynamics_jacobian(DynamicsJacFn jac_fn) override { dynamics_jac_ = std::move(jac_fn); }

    void set_extra_costs(StageCostFn stage_fn, TerminalCostFn terminal_fn) {
      extra_stage_cost_    = std::move(stage_fn);
      extra_terminal_cost_ = std::move(terminal_fn);
    }

    std::vector<control_t> solve(state_t x_t, state_t x_tar) override {
      const double ts = omp_get_wtime();
      const size_t N  = param_.T;
      if (N == 0) {
        solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
        return {};
      }
      if (x_traj_.size() != N + 1) {
        allocate_buffers(N);
      }

      angle_normalize(x_t);
      angle_normalize(x_tar);

      Q_cur_       = Q_mat_;
      QT_cur_      = QT_mat_;
      Q_cur_diag_  = Q_diag_;
      QT_cur_diag_ = QT_diag_;

      // 非ホロノミック向け：対向二輪は2段階制御（アプローチ → その場旋回）、アッカーマンはその場旋回禁止＋切り返し対応
      if (!is_holonomic_ && x_idx_ < DIM_X && y_idx_ < DIM_X && yaw_idx_ < DIM_X) {
        constexpr Scalar kPi             = static_cast<Scalar>(3.14159265358979323846);
        constexpr Scalar kRevEnterAngle  = static_cast<Scalar>(1.92); // 約 110 deg（バック移行）
        constexpr Scalar kRevExitAngle   = static_cast<Scalar>(1.22); // 約 70 deg（前進復帰）
        const Eigen::Index ix            = static_cast<Eigen::Index>(x_idx_);
        const Eigen::Index iy            = static_cast<Eigen::Index>(y_idx_);
        const Eigen::Index iyaw          = static_cast<Eigen::Index>(yaw_idx_);
        const Scalar dx                  = x_tar(ix) - x_t(ix);
        const Scalar dy                  = x_tar(iy) - x_t(iy);
        const Scalar dist                = std::hypot(dx, dy);
        const Scalar enter_dist          = static_cast<Scalar>(param_.terminal_distance);
        const Scalar exit_dist           = enter_dist * static_cast<Scalar>(1.5);
        const Scalar taper_start         = std::max(static_cast<Scalar>(0.50), enter_dist * static_cast<Scalar>(2.5));
        const Scalar reverse_dist        = std::max(static_cast<Scalar>(0.50), exit_dist * static_cast<Scalar>(1.5));
        const Scalar yaw_stop_tol        = static_cast<Scalar>(std::max(1e-3, param_.ilqr.yaw_stop_tol));
        const bool align_final_yaw       = (QT_mat_(iyaw, iyaw) > static_cast<Scalar>(1e-6)) || (Q_mat_(iyaw, iyaw) > static_cast<Scalar>(1e-6));

        // 目標位置が大きく更新された場合は到達圏・バック状態をリセット
        if (!has_prev_goal_ || std::hypot(x_tar(ix) - prev_goal_x_, x_tar(iy) - prev_goal_y_) > static_cast<Scalar>(0.05)) {
          in_terminal_zone_ = false;
          reverse_mode_     = false;
          prev_goal_x_      = x_tar(ix);
          prev_goal_y_      = x_tar(iy);
          has_prev_goal_    = true;
        }

        if (is_ackermann_) {
          // アッカーマンはその場旋回不可：位置・姿勢ともに到達許容内なら停止、そうでなければ常に iLQR で最適化（切り返し含む）
          const Scalar yaw_err = common_utils::normalize_angle(x_tar(iyaw) - x_t(iyaw));
          const bool yaw_done  = !align_final_yaw || (std::abs(yaw_err) < yaw_stop_tol);
          if (dist < enter_dist && yaw_done) {
            std::fill(u_bar_.begin(), u_bar_.end(), control_t::Zero());
            std::fill(opt_path_.begin(), opt_path_.end(), x_t);
            cost_history_.assign(1, static_cast<Scalar>(0.0));
            solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
            return u_bar_;
          }

          const Scalar tan_max    = std::max(static_cast<Scalar>(0.05), std::tan(static_cast<Scalar>(std::clamp(param_.max_steer_angle, 0.05, 1.35))));
          const Scalar min_r      = wheelbase_ / tan_max;
          const Scalar align_dist = std::max(static_cast<Scalar>(1.2), static_cast<Scalar>(1.8) * min_r);
          if (dist > align_dist) {
            // 遠距離は進行方向を目標 yaw とし、ゴール近傍に入ったら最終ゴール姿勢をそのまま維持して滑らかに進入
            Scalar heading = std::atan2(dy, dx);
            x_tar(iyaw)    = heading;
          }
          // 後退モード判定（シード生成の参考用）
          if (dist < std::max(static_cast<Scalar>(1.5), static_cast<Scalar>(2.0) * min_r) && VEL_MIN[0] < static_cast<Scalar>(-1e-3)) {
            const Scalar heading     = std::atan2(dy, dx);
            const Scalar abs_err_fwd = std::abs(common_utils::normalize_angle(heading - x_t(iyaw)));
            if (!reverse_mode_ && abs_err_fwd > kRevEnterAngle) {
              reverse_mode_ = true;
            } else if (reverse_mode_ && abs_err_fwd < kRevExitAngle) {
              reverse_mode_ = false;
            }
          } else {
            reverse_mode_ = false;
          }
        } else {
          // 対向二輪向け：到達圏のヒステリシス更新
          if (dist < enter_dist) {
            in_terminal_zone_ = true;
          } else if (dist > exit_dist) {
            in_terminal_zone_ = false;
          }

          if (in_terminal_zone_) {
            reverse_mode_        = false;
            const Scalar yaw_err = common_utils::normalize_angle(x_tar(iyaw) - x_t(iyaw));
            const bool yaw_done  = !align_final_yaw || (std::abs(yaw_err) < yaw_stop_tol);
            if (yaw_done) {
              // ゴール収束：ゼロ入力を返して停止
              std::fill(u_bar_.begin(), u_bar_.end(), control_t::Zero());
              std::fill(opt_path_.begin(), opt_path_.end(), x_t);
              cost_history_.assign(1, static_cast<Scalar>(0.0));
              solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
              return u_bar_;
            }

            // 最終姿勢合わせフェーズ：並進 (vx=0) と競合させず純粋なその場旋回で滑らかに収束
            if constexpr (DIM_U >= 3) {
              const Scalar dt = static_cast<Scalar>(param_.dt);
              const Scalar kp = static_cast<Scalar>(2.0);
              state_t x_sim   = x_t;
              for (size_t k = 0; k < N; ++k) {
                const Scalar e = common_utils::normalize_angle(x_tar(iyaw) - x_sim(iyaw));
                control_t u_k  = control_t::Zero();
                if (std::abs(e) >= static_cast<Scalar>(0.5) * yaw_stop_tol) {
                  u_k(2) = std::clamp(kp * e, VEL_MIN[2], VEL_MAX[2]);
                }
                u_bar_[k]    = u_k;
                x_sim        = f_(x_sim, u_k, dt);
                angle_normalize(x_sim);
                opt_path_[k] = x_sim;
              }
              cost_history_.assign(1, yaw_err * yaw_err);
              solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
              spdlog::debug("iLQR terminal align time: {} [s], yaw_err: {}", solve_time_, yaw_err);
              return u_bar_;
            }
          } else {
            // アプローチフェーズ：ゴール方向を目標 yaw にする
            Scalar heading = std::atan2(dy, dx);
            // 近距離かつバック許可時のみヒステリシス付きで前後切替
            if (dist < reverse_dist && VEL_MIN[0] < static_cast<Scalar>(-1e-3)) {
              const Scalar abs_err_fwd = std::abs(common_utils::normalize_angle(heading - x_t(iyaw)));
              if (!reverse_mode_ && abs_err_fwd > kRevEnterAngle) {
                reverse_mode_ = true;
              } else if (reverse_mode_ && abs_err_fwd < kRevExitAngle) {
                reverse_mode_ = false;
              }
            } else {
              reverse_mode_ = false;
            }
            if (reverse_mode_) {
              heading = common_utils::normalize_angle(heading + kPi);
            }
            x_tar(iyaw) = heading;

            // 到達圏手前でも yaw 重みを 0 に落とし切らず下限 (0.25) を残し、v≈0 での横ズレ停留を防止
            constexpr Scalar kMinYawScale = static_cast<Scalar>(0.25);
            Scalar yaw_scale              = static_cast<Scalar>(1.0);
            if (dist < taper_start) {
              const Scalar denom = std::max(static_cast<Scalar>(1e-6), taper_start - enter_dist);
              const Scalar ratio = std::clamp((dist - enter_dist) / denom, static_cast<Scalar>(0.0), static_cast<Scalar>(1.0));
              yaw_scale          = kMinYawScale + (static_cast<Scalar>(1.0) - kMinYawScale) * ratio;
            }
            const Scalar q_yaw  = Q_mat_(iyaw, iyaw) * yaw_scale;
            const Scalar qt_yaw = QT_mat_(iyaw, iyaw) * yaw_scale;
            Q_cur_(iyaw, iyaw)  = q_yaw;
            QT_cur_(iyaw, iyaw) = qt_yaw;
            Q_cur_diag_(iyaw)   = q_yaw;
            QT_cur_diag_(iyaw)  = qt_yaw;
          }
        }
      }
      angle_normalize(x_tar);
      x_tar_cur_ = x_tar;

      // 障害物接近・遮蔽時は直線方向への yaw コストを緩和して迂回を妨げないようにする
      bool obstacle_blocking = false;
      if (has_obstacles_ && !is_holonomic_ && x_idx_ < DIM_X && y_idx_ < DIM_X && yaw_idx_ < DIM_X) {
        const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
        const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
        const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
        const Scalar dx_g       = x_tar_cur_(ix) - x_t(ix);
        const Scalar dy_g       = x_tar_cur_(iy) - x_t(iy);
        const Scalar dist_g     = std::hypot(dx_g, dy_g);
        const Scalar check_len  = std::min(dist_g, static_cast<Scalar>(param_.T * param_.dt) * std::max(std::abs(VEL_MAX[0]), static_cast<Scalar>(0.3)));
        const int n_chk         = std::max(2, static_cast<int>(std::ceil(check_len / std::max(static_cast<Scalar>(0.1), map_resolution_))));
        for (int s = 0; s <= n_chk; ++s) {
          const Scalar frac = (dist_g > static_cast<Scalar>(1e-4)) ? (check_len * static_cast<Scalar>(s) / (static_cast<Scalar>(n_chk) * dist_g)) : static_cast<Scalar>(0.0);
          Scalar sd = static_cast<Scalar>(0.0), gx = static_cast<Scalar>(0.0), gy = static_cast<Scalar>(0.0);
          if (sample_sdf(static_cast<double>(x_t(ix) + dx_g * frac), static_cast<double>(x_t(iy) + dy_g * frac), sd, gx, gy)) {
            if (sd < d_safe_) {
              obstacle_blocking = true;
              break;
            }
          }
        }
        if (obstacle_blocking) {
          const Scalar q_yaw  = Q_cur_(iyaw, iyaw) * static_cast<Scalar>(0.1);
          const Scalar qt_yaw = QT_cur_(iyaw, iyaw) * static_cast<Scalar>(0.1);
          Q_cur_(iyaw, iyaw)  = q_yaw;
          QT_cur_(iyaw, iyaw) = qt_yaw;
          Q_cur_diag_(iyaw)   = q_yaw;
          QT_cur_diag_(iyaw)  = qt_yaw;
        }
      }

      init_control_sequence(N, x_t, x_tar_cur_, obstacle_blocking);
      Scalar current_cost = rollout(x_t, u_bar_, x_traj_, x_tar_cur_);
      cost_history_.assign(1, current_cost);

      Scalar reg                         = static_cast<Scalar>(param_.ilqr.reg_init);
      const std::array<Scalar, 6> alphas = {static_cast<Scalar>(1.0), static_cast<Scalar>(0.5), static_cast<Scalar>(0.25),
                                            static_cast<Scalar>(0.1), static_cast<Scalar>(0.03), static_cast<Scalar>(0.01)};
      bool need_linearize                = true;

      for (size_t iter = 0; iter < param_.ilqr.max_iter; ++iter) {
        if (need_linearize) {
          linearize_trajectory(N);
          need_linearize = false;
        }

        bool backward_ok = false;
        while (reg <= static_cast<Scalar>(param_.ilqr.reg_max)) {
          if (backward_pass(N, reg)) {
            backward_ok = true;
            break;
          }
          reg *= static_cast<Scalar>(param_.ilqr.reg_factor);
        }

        if (!backward_ok) {
          spdlog::warn("iLQR backward pass failed at reg={}", reg);
          break;
        }

        bool accepted    = false;
        Scalar best_cost = current_cost;
        for (Scalar alpha : alphas) {
          const Scalar cand_cost = forward_line_search(x_t, x_tar_cur_, N, alpha, current_cost, u_cand_, x_cand_);
          if (std::isfinite(cand_cost) && cand_cost < current_cost) {
            u_bar_.swap(u_cand_);
            x_traj_.swap(x_cand_);
            best_cost = cand_cost;
            accepted  = true;
            break;
          }
        }

        if (accepted) {
          const Scalar rel_impr = (current_cost - best_cost) / std::max(static_cast<Scalar>(1.0), std::abs(current_cost));
          current_cost          = best_cost;
          cost_history_.push_back(current_cost);
          reg            = std::max(static_cast<Scalar>(param_.ilqr.reg_min), reg / static_cast<Scalar>(3.0));
          need_linearize = true;
          if (rel_impr < static_cast<Scalar>(param_.ilqr.cost_tol)) {
            break;
          }
        } else {
          // 軌道は未更新のため次反復で再線形化をスキップし、正則化のみ引き上げる
          reg = std::min(static_cast<Scalar>(param_.ilqr.reg_max), reg * static_cast<Scalar>(param_.ilqr.reg_factor));
          if (reg >= static_cast<Scalar>(param_.ilqr.reg_max)) {
            break;
          }
        }
      }

      // 出力用の最適経路と最適入力を先にコピー（シフト前の u_bar_[0] を確実に返す）
      opt_path_.assign(x_traj_.begin() + 1, x_traj_.end());
      std::vector<control_t> result(u_bar_.begin(), u_bar_.end());

      // 最終安全ブレーキ：直近ステップが障害物へ突入している場合の緊急回避・停止
      if (has_obstacles_ && !is_holonomic_ && x_idx_ < DIM_X && y_idx_ < DIM_X && yaw_idx_ < DIM_X) {
        if constexpr (DIM_U >= 3) {
          const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
          const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
          const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
          const size_t n_imm      = std::min<size_t>(3, N);
          Scalar min_imm_sdf      = static_cast<Scalar>(1e9);
          for (size_t k = 1; k <= n_imm; ++k) {
            Scalar sd = static_cast<Scalar>(0.0), gx = static_cast<Scalar>(0.0), gy = static_cast<Scalar>(0.0);
            if (sample_sdf(static_cast<double>(x_traj_[k](ix)), static_cast<double>(x_traj_[k](iy)), sd, gx, gy)) {
              min_imm_sdf = std::min(min_imm_sdf, sd);
            }
            if (is_ackermann_) {
              const Scalar cy = std::cos(x_traj_[k](iyaw));
              const Scalar sy = std::sin(x_traj_[k](iyaw));
              if (sample_sdf(static_cast<double>(x_traj_[k](ix) + wheelbase_ * cy),
                             static_cast<double>(x_traj_[k](iy) + wheelbase_ * sy), sd, gx, gy)) {
                min_imm_sdf = std::min(min_imm_sdf, sd);
              }
            }
          }
          if (min_imm_sdf < static_cast<Scalar>(0.05)) {
            const Scalar yaw     = x_t(iyaw);
            const Scalar r_probe = std::max(static_cast<Scalar>(0.35), d_safe_);
            Scalar sd_l = static_cast<Scalar>(0.0), sd_r = static_cast<Scalar>(0.0), gx = static_cast<Scalar>(0.0), gy = static_cast<Scalar>(0.0);
            const bool ok_l = sample_sdf(static_cast<double>(x_t(ix) + r_probe * std::cos(yaw + static_cast<Scalar>(0.8))),
                                         static_cast<double>(x_t(iy) + r_probe * std::sin(yaw + static_cast<Scalar>(0.8))), sd_l, gx, gy);
            const bool ok_r = sample_sdf(static_cast<double>(x_t(ix) + r_probe * std::cos(yaw - static_cast<Scalar>(0.8))),
                                         static_cast<double>(x_t(iy) + r_probe * std::sin(yaw - static_cast<Scalar>(0.8))), sd_r, gx, gy);
            if (is_ackermann_) {
              // アッカーマンはその場旋回不可：後方が安全かつ後退許可なら逆ステア低速後退で脱出、そうでなければ安全停止
              Scalar sd_b     = static_cast<Scalar>(0.0);
              const bool ok_b = sample_sdf(static_cast<double>(x_t(ix) - r_probe * std::cos(yaw)),
                                           static_cast<double>(x_t(iy) - r_probe * std::sin(yaw)), sd_b, gx, gy);
              const bool can_back = (VEL_MIN[0] < static_cast<Scalar>(-1e-3)) && ok_b && (sd_b > static_cast<Scalar>(0.12));
              // 左が空いていれば前部を左へ向けたい → 後退時は右ステア(delta<0)で車体前部が左へ回る
              const Scalar escape_steer = (ok_l && ok_r && sd_r > sd_l) ? (static_cast<Scalar>(0.75) * VEL_MAX[2])
                                                                        : (static_cast<Scalar>(0.75) * VEL_MIN[2]);
              for (size_t k = 0; k < std::min<size_t>(5, N); ++k) {
                if (result[k](0) > static_cast<Scalar>(0.0)) {
                  if (can_back) {
                    result[k](0) = std::clamp(static_cast<Scalar>(0.5) * VEL_MIN[0], VEL_MIN[0], static_cast<Scalar>(0.0));
                    result[k](2) = std::clamp(escape_steer, VEL_MIN[2], VEL_MAX[2]);
                  } else {
                    result[k](0) = static_cast<Scalar>(0.0);
                  }
                }
              }
            } else {
              const Scalar turn_w = (ok_l && ok_r && sd_r > sd_l) ? (static_cast<Scalar>(0.7) * VEL_MIN[2]) : (static_cast<Scalar>(0.7) * VEL_MAX[2]);
              for (size_t k = 0; k < std::min<size_t>(5, N); ++k) {
                if (result[k](0) > static_cast<Scalar>(0.0)) result[k](0) = static_cast<Scalar>(0.0);
                result[k](2) = std::clamp(turn_w, VEL_MIN[2], VEL_MAX[2]);
              }
            }
          }
        }
      }

      // 次回ステップのウォームスタート用に左シフト
      for (size_t k = 0; k + 1 < N; ++k) {
        u_bar_[k] = u_bar_[k + 1];
      }

      solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
      spdlog::debug("iLQR solve time: {} [s], cost: {}", solve_time_, current_cost);
      return result;
    }

    Scalar get_solve_time() const override { return solve_time_; }
    const std::vector<state_t>& get_opt_path() const override { return opt_path_; }
    const std::vector<std::vector<state_t>>& get_sample_path() const override { return empty_sample_path_; }
    const std::vector<Scalar>& get_cost() const override { return cost_history_; }

  private:
    template <typename Mat>
    static bool is_diagonal_matrix(const Mat& m) {
      Mat off_diag = m;
      off_diag.diagonal().setZero();
      return off_diag.isZero(static_cast<Scalar>(1e-12));
    }

    void estimate_map_resolution() {
      map_resolution_ = static_cast<Scalar>(0.05);
      inv_2h_         = static_cast<Scalar>(10.0);
      map_inv_res_    = 20.0;
      map_origin_x_   = 0.0;
      map_origin_y_   = 0.0;
      map_origin_ix_  = 0.0;
      map_origin_iy_  = 0.0;
      map_w_          = 0;
      map_h_          = 0;
      step_cells_     = 1;
      has_obstacles_  = false;
      sdf_.clear();
      if (!map_) return;
      if (map_->info.resolution > 1e-9 && map_->info.width > 0 && map_->info.height > 0 &&
          map_->data.size() >= static_cast<size_t>(map_->info.width) * static_cast<size_t>(map_->info.height)) {
        const double res = map_->info.resolution;
        const double h   = std::clamp(res, 0.02, 0.25);
        map_resolution_  = static_cast<Scalar>(h);
        inv_2h_          = static_cast<Scalar>(0.5 / h);
        map_inv_res_     = 1.0 / res;
        map_origin_x_    = map_->info.origin.x();
        map_origin_y_    = map_->info.origin.y();
        map_origin_ix_   = std::round(-map_origin_x_ * map_inv_res_);
        map_origin_iy_   = std::round(-map_origin_y_ * map_inv_res_);
        map_w_           = static_cast<int>(map_->info.width);
        map_h_           = static_cast<int>(map_->info.height);
        step_cells_      = std::max(1, static_cast<int>(std::lround(h * map_inv_res_)));
        d_safe_          = static_cast<Scalar>(std::clamp(std::max(0.45, 3.0 * res), 0.35, 0.75));
        build_signed_distance_field();
      }
    }

    // 2パス Chamfer 距離変換による符号付き距離場 (ESDF) の構築
    // 障害物内部でも負の距離が単調減少し、常に最寄りの自由空間へ向かう非ゼロ勾配を保証する
    void build_signed_distance_field() {
      const size_t n_cells = static_cast<size_t>(map_w_) * static_cast<size_t>(map_h_);
      const int8_t* data   = map_->data.data();
      const int lethal_thr = param_.use_cost_map
                                 ? std::clamp(static_cast<int>(std::lround(param_.max_cost_map_value * 100.0)), 60, 100)
                                 : static_cast<int>(ext::GridMap::WALL_VALUE);

      constexpr float kInf  = 1e6f;
      constexpr float kDiag = 1.41421356f;
      std::vector<float> d_out(n_cells, kInf);
      std::vector<float> d_in(n_cells, kInf);
      bool any_obs  = false;
      bool any_free = false;

      for (size_t i = 0; i < n_cells; ++i) {
        if (static_cast<int>(data[i]) >= lethal_thr) {
          d_out[i] = 0.0f;
          any_obs  = true;
        } else {
          d_in[i]  = 0.0f;
          any_free = true;
        }
      }

      has_obstacles_ = any_obs && any_free;
      if (!has_obstacles_) {
        sdf_.clear();
        return;
      }

      auto chamfer_pass = [this](std::vector<float>& d) {
        const int w = map_w_;
        const int h = map_h_;
        for (int y = 0; y < h; ++y) {
          const size_t row = static_cast<size_t>(y) * static_cast<size_t>(w);
          for (int x = 0; x < w; ++x) {
            float v = d[row + static_cast<size_t>(x)];
            if (v == 0.0f) continue;
            if (x > 0) v = std::min(v, d[row + static_cast<size_t>(x - 1)] + 1.0f);
            if (y > 0) v = std::min(v, d[row - static_cast<size_t>(w) + static_cast<size_t>(x)] + 1.0f);
            if (x > 0 && y > 0) v = std::min(v, d[row - static_cast<size_t>(w) + static_cast<size_t>(x - 1)] + kDiag);
            if (x + 1 < w && y > 0) v = std::min(v, d[row - static_cast<size_t>(w) + static_cast<size_t>(x + 1)] + kDiag);
            d[row + static_cast<size_t>(x)] = v;
          }
        }
        for (int y = h - 1; y >= 0; --y) {
          const size_t row = static_cast<size_t>(y) * static_cast<size_t>(w);
          for (int x = w - 1; x >= 0; --x) {
            float v = d[row + static_cast<size_t>(x)];
            if (v == 0.0f) continue;
            if (x + 1 < w) v = std::min(v, d[row + static_cast<size_t>(x + 1)] + 1.0f);
            if (y + 1 < h) v = std::min(v, d[row + static_cast<size_t>(w) + static_cast<size_t>(x)] + 1.0f);
            if (x + 1 < w && y + 1 < h) v = std::min(v, d[row + static_cast<size_t>(w) + static_cast<size_t>(x + 1)] + kDiag);
            if (x > 0 && y + 1 < h) v = std::min(v, d[row + static_cast<size_t>(w) + static_cast<size_t>(x - 1)] + kDiag);
            d[row + static_cast<size_t>(x)] = v;
          }
        }
      };

      chamfer_pass(d_out);
      chamfer_pass(d_in);

      const float res_f = static_cast<float>(map_->info.resolution);
      sdf_.resize(n_cells);
      for (size_t i = 0; i < n_cells; ++i) {
        sdf_[i] = (d_out[i] - d_in[i]) * res_f;
      }
    }

    inline bool sample_sdf(double x, double y, Scalar& sdf_out, Scalar& gx_out, Scalar& gy_out) const {
      if (!has_obstacles_ || map_w_ < 2 || map_h_ < 2 || sdf_.empty()) return false;
      const double fx = (x - map_origin_x_) * map_inv_res_ - 0.5;
      const double fy = (y - map_origin_y_) * map_inv_res_ - 0.5;
      if (fx < 0.0 || fy < 0.0 || fx >= static_cast<double>(map_w_ - 1) || fy >= static_cast<double>(map_h_ - 1)) return false;
      const int x0    = static_cast<int>(std::floor(fx));
      const int y0    = static_cast<int>(std::floor(fy));
      const double tx = fx - static_cast<double>(x0);
      const double ty = fy - static_cast<double>(y0);
      const size_t r0 = static_cast<size_t>(y0) * static_cast<size_t>(map_w_);
      const size_t r1 = r0 + static_cast<size_t>(map_w_);
      const double s00 = static_cast<double>(sdf_[r0 + static_cast<size_t>(x0)]);
      const double s10 = static_cast<double>(sdf_[r0 + static_cast<size_t>(x0 + 1)]);
      const double s01 = static_cast<double>(sdf_[r1 + static_cast<size_t>(x0)]);
      const double s11 = static_cast<double>(sdf_[r1 + static_cast<size_t>(x0 + 1)]);
      const double s0  = s00 + tx * (s10 - s00);
      const double s1  = s01 + tx * (s11 - s01);
      sdf_out          = static_cast<Scalar>(s0 + ty * (s1 - s0));
      gx_out           = static_cast<Scalar>(((s10 - s00) * (1.0 - ty) + (s11 - s01) * ty) * map_inv_res_);
      gy_out           = static_cast<Scalar>(((s01 - s00) * (1.0 - tx) + (s11 - s10) * tx) * map_inv_res_);
      return true;
    }

    inline void angle_normalize(state_t& x) const {
      if (!param_.angle_normalization) return;
      for (const size_t idx : angle_index_) {
        x(static_cast<Eigen::Index>(idx)) = common_utils::normalize_angle(x(static_cast<Eigen::Index>(idx)));
      }
    }

    inline state_t state_error(const state_t& x_s, const state_t& x_tar) const {
      state_t err = x_s - x_tar;
      angle_normalize(err);
      return err;
    }

    inline control_t clamp(const control_t& v) const {
      control_t res;
      for (size_t i = 0; i < DIM_U; ++i) {
        res(static_cast<Eigen::Index>(i)) = std::clamp(v(static_cast<Eigen::Index>(i)), VEL_MIN[i], VEL_MAX[i]);
      }
      return res;
    }

    // 整数グリッド座標＋LUT による正規化障害物度 [0, 1]
    inline Scalar raw_obstacle_level_idx(const int8_t* map_data, int gx, int gy) const {
      if (gx < 0 || gx >= map_w_ || gy < 0 || gy >= map_h_) return static_cast<Scalar>(0.0);
      const int8_t raw = map_data[static_cast<size_t>(gy) * static_cast<size_t>(map_w_) + static_cast<size_t>(gx)];
      if (raw <= 0) return static_cast<Scalar>(0.0);
      return obs_level_lut_[static_cast<size_t>(raw <= 100 ? raw : 100)];
    }

    // 離散グリッドを 3x3 ガウス平滑化して連続的な障害物度 r in [0, 1] を取得
    inline Scalar smoothed_obstacle_level(double x, double y, const int8_t* map_data) const {
      if (!map_data) return static_cast<Scalar>(0.0);
      const int gx = static_cast<int>(std::floor((x - map_origin_x_) * map_inv_res_));
      const int gy = static_cast<int>(std::floor((y - map_origin_y_) * map_inv_res_));
      const int s  = step_cells_;
      Scalar acc   = static_cast<Scalar>(4.0) * raw_obstacle_level_idx(map_data, gx, gy);
      acc += static_cast<Scalar>(2.0) * raw_obstacle_level_idx(map_data, gx + s, gy);
      acc += static_cast<Scalar>(2.0) * raw_obstacle_level_idx(map_data, gx - s, gy);
      acc += static_cast<Scalar>(2.0) * raw_obstacle_level_idx(map_data, gx, gy + s);
      acc += static_cast<Scalar>(2.0) * raw_obstacle_level_idx(map_data, gx, gy - s);
      acc += raw_obstacle_level_idx(map_data, gx + s, gy + s);
      acc += raw_obstacle_level_idx(map_data, gx + s, gy - s);
      acc += raw_obstacle_level_idx(map_data, gx - s, gy + s);
      acc += raw_obstacle_level_idx(map_data, gx - s, gy - s);
      return acc * static_cast<Scalar>(0.0625);
    }

    inline Scalar eval_point_obstacle_cost(double px, double py, const int8_t* map_data) const {
      Scalar cost = static_cast<Scalar>(0.0);
      Scalar sd = static_cast<Scalar>(0.0), gx = static_cast<Scalar>(0.0), gy = static_cast<Scalar>(0.0);
      if (sample_sdf(px, py, sd, gx, gy) && sd < d_safe_) {
        const Scalar inv_ds = static_cast<Scalar>(1.0) / d_safe_;
        const Scalar phi    = (d_safe_ - sd) * inv_ds;
        cost += obstacle_cost_ * phi * phi;
        if (sd < static_cast<Scalar>(0.0)) {
          const Scalar pen = -sd * inv_ds;
          cost += static_cast<Scalar>(3.0) * obstacle_cost_ * pen * pen;
        }
      }

      if (param_.use_cost_map) {
        const Scalar r = smoothed_obstacle_level(px, py, map_data);
        cost += static_cast<Scalar>(0.25) * obstacle_cost_ * r * r;
      }
      return cost;
    }

    // ESDF 滑らかバリアコスト + コストマップ（アッカーマン時は後輪軸＋前輪軸の2点評価で車体先端の接触を防止）
    inline Scalar map_obstacle_cost(const state_t& x_s, const int8_t* map_data) const {
      if (!map_data || x_idx_ >= DIM_X || y_idx_ >= DIM_X) return static_cast<Scalar>(0.0);
      const double px = static_cast<double>(x_s(static_cast<Eigen::Index>(x_idx_)));
      const double py = static_cast<double>(x_s(static_cast<Eigen::Index>(y_idx_)));
      Scalar cost     = eval_point_obstacle_cost(px, py, map_data);
      if (is_ackermann_ && yaw_idx_ < DIM_X) {
        const double yaw = static_cast<double>(x_s(static_cast<Eigen::Index>(yaw_idx_)));
        const double fx  = px + static_cast<double>(wheelbase_) * std::cos(yaw);
        const double fy  = py + static_cast<double>(wheelbase_) * std::sin(yaw);
        cost += eval_point_obstacle_cost(fx, fy, map_data);
      }
      return cost;
    }

    void eval_point_obstacle_derivatives(double px, double py, const int8_t* map_data, Scalar& out_gx, Scalar& out_gy, Scalar& out_hxx,
                                         Scalar& out_hxy, Scalar& out_hyy) const {
      out_gx = out_gy = out_hxx = out_hxy = out_hyy = static_cast<Scalar>(0.0);

      // 1. ESDF バリア項（障害物内部でも非ゼロ勾配で確実に外へ押し出す）
      Scalar sd = static_cast<Scalar>(0.0), g_x = static_cast<Scalar>(0.0), g_y = static_cast<Scalar>(0.0);
      if (sample_sdf(px, py, sd, g_x, g_y) && sd < d_safe_) {
        const Scalar inv_ds  = static_cast<Scalar>(1.0) / d_safe_;
        const Scalar inv_ds2 = inv_ds * inv_ds;
        const Scalar phi     = (d_safe_ - sd) * inv_ds;
        const Scalar w2      = static_cast<Scalar>(2.0) * obstacle_cost_;
        Scalar d_coeff       = -w2 * phi * inv_ds;
        Scalar h_coeff       = w2 * inv_ds2;
        if (sd < static_cast<Scalar>(0.0)) {
          const Scalar pen = -sd * inv_ds;
          d_coeff -= static_cast<Scalar>(6.0) * obstacle_cost_ * pen * inv_ds;
          h_coeff += static_cast<Scalar>(6.0) * obstacle_cost_ * inv_ds2;
        }
        out_gx += d_coeff * g_x;
        out_gy += d_coeff * g_y;
        out_hxx += h_coeff * g_x * g_x;
        out_hxy += h_coeff * g_x * g_y;
        out_hyy += h_coeff * g_y * g_y;
      }

      if (!param_.use_cost_map) return;

      // 2. ソフトコストマップ勾配（傾斜やインフレーション帯域）
      const int gx = static_cast<int>(std::floor((px - map_origin_x_) * map_inv_res_));
      const int gy = static_cast<int>(std::floor((py - map_origin_y_) * map_inv_res_));
      const int s  = step_cells_;

      Scalar c[5][5]   = {};
      bool any_nonzero = false;
      for (int a = -2; a <= 2; ++a) {
        const int cx    = gx + a * s;
        const int b_min = (a == -2 || a == 2) ? -1 : -2;
        const int b_max = (a == -2 || a == 2) ? 1 : 2;
        for (int b = b_min; b <= b_max; ++b) {
          const Scalar val = raw_obstacle_level_idx(map_data, cx, gy + b * s);
          c[a + 2][b + 2]  = val;
          if (val > static_cast<Scalar>(0.0)) any_nonzero = true;
        }
      }
      if (!any_nonzero) return;

      auto smooth_at = [&c](int i, int j) -> Scalar {
        return (static_cast<Scalar>(4.0) * c[i][j] +
                static_cast<Scalar>(2.0) * (c[i + 1][j] + c[i - 1][j] + c[i][j + 1] + c[i][j - 1]) +
                (c[i + 1][j + 1] + c[i + 1][j - 1] + c[i - 1][j + 1] + c[i - 1][j - 1])) *
               static_cast<Scalar>(0.0625);
      };

      const Scalar r0    = smooth_at(2, 2);
      const Scalar dr_dx = (smooth_at(3, 2) - smooth_at(1, 2)) * inv_2h_;
      const Scalar dr_dy = (smooth_at(2, 3) - smooth_at(2, 1)) * inv_2h_;
      if (dr_dx == static_cast<Scalar>(0.0) && dr_dy == static_cast<Scalar>(0.0)) return;

      const Scalar w2_soft = static_cast<Scalar>(0.5) * obstacle_cost_;
      out_gx += w2_soft * r0 * dr_dx;
      out_gy += w2_soft * r0 * dr_dy;
      out_hxx += w2_soft * dr_dx * dr_dx;
      out_hxy += w2_soft * dr_dx * dr_dy;
      out_hyy += w2_soft * dr_dy * dr_dy;
    }

    // ESDF 勾配・Gauss-Newton ヘッセ + ソフトコストマップ勾配（アッカーマン時は前輪軸点も連鎖律で反映）
    void add_map_obstacle_derivatives(const state_t& x_s, const int8_t* map_data, state_t& grad_x, StateMat& hess_xx) const {
      if (!map_data || x_idx_ >= DIM_X || y_idx_ >= DIM_X) return;
      const Eigen::Index ix = static_cast<Eigen::Index>(x_idx_);
      const Eigen::Index iy = static_cast<Eigen::Index>(y_idx_);
      const double px       = static_cast<double>(x_s(ix));
      const double py       = static_cast<double>(x_s(iy));

      Scalar gx = 0, gy = 0, hxx = 0, hxy = 0, hyy = 0;
      eval_point_obstacle_derivatives(px, py, map_data, gx, gy, hxx, hxy, hyy);
      grad_x(ix) += gx;
      grad_x(iy) += gy;
      hess_xx(ix, ix) += hxx;
      hess_xx(ix, iy) += hxy;
      hess_xx(iy, ix) += hxy;
      hess_xx(iy, iy) += hyy;

      if (is_ackermann_ && yaw_idx_ < DIM_X) {
        const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
        const Scalar yaw        = x_s(iyaw);
        const Scalar cy         = std::cos(yaw);
        const Scalar sy         = std::sin(yaw);
        const double fx         = px + static_cast<double>(wheelbase_ * cy);
        const double fy         = py + static_cast<double>(wheelbase_ * sy);
        Scalar fgx = 0, fgy = 0, fhxx = 0, fhxy = 0, fhyy = 0;
        eval_point_obstacle_derivatives(fx, fy, map_data, fgx, fgy, fhxx, fhxy, fhyy);
        if (fgx != static_cast<Scalar>(0.0) || fgy != static_cast<Scalar>(0.0) || fhxx != static_cast<Scalar>(0.0) ||
            fhyy != static_cast<Scalar>(0.0)) {
          // J = d(fx, fy) / d(x, y, yaw) = [[1, 0, jx], [0, 1, jy]] with jx = -L*sin(yaw), jy = L*cos(yaw)
          const Scalar jx = -wheelbase_ * sy;
          const Scalar jy = wheelbase_ * cy;
          grad_x(ix) += fgx;
          grad_x(iy) += fgy;
          grad_x(iyaw) += fgx * jx + fgy * jy;

          // Gauss-Newton Hessian J^T H_f J (guaranteed PSD)
          const Scalar hx_yaw = fhxx * jx + fhxy * jy;
          const Scalar hy_yaw = fhxy * jx + fhyy * jy;
          const Scalar h_yyaw = jx * hx_yaw + jy * hy_yaw;
          hess_xx(ix, ix) += fhxx;
          hess_xx(ix, iy) += fhxy;
          hess_xx(iy, ix) += fhxy;
          hess_xx(iy, iy) += fhyy;
          hess_xx(ix, iyaw) += hx_yaw;
          hess_xx(iyaw, ix) += hx_yaw;
          hess_xx(iy, iyaw) += hy_yaw;
          hess_xx(iyaw, iy) += hy_yaw;
          hess_xx(iyaw, iyaw) += h_yyaw;
        }
      }
    }

    // 入力変化率コスト: w_du * sum_j (u_k(j) - v_k(j))^2
    inline Scalar control_smoothness_cost(const state_t& x_s, const control_t& u_s) const {
      if (u_diff_weight_ <= static_cast<Scalar>(0.0)) return static_cast<Scalar>(0.0);
      Scalar acc = static_cast<Scalar>(0.0);
      for (size_t j = 0; j < DIM_U; ++j) {
        if (VEL_MIN[j] >= VEL_MAX[j]) continue;
        const size_t iv = vel_state_idx_[j];
        if (iv >= DIM_X) continue;
        const Scalar diff = u_s(static_cast<Eigen::Index>(j)) - x_s(static_cast<Eigen::Index>(iv));
        acc += diff * diff;
      }
      return u_diff_weight_ * acc;
    }

    inline Scalar total_stage_cost(size_t k, const state_t& x_s, const control_t& u_s, const state_t& x_tar, const int8_t* map_data) const {
      const state_t err   = state_error(x_s, x_tar);
      const Scalar x_cost = is_Q_diag_ ? (err.array().square() * Q_cur_diag_.array()).sum() : (err.transpose() * Q_cur_ * err)(0, 0);
      const Scalar u_cost = is_R_diag_ ? (u_s.array().square() * R_diag_.array()).sum() : (u_s.transpose() * R_mat_ * u_s)(0, 0);
      Scalar c            = x_cost + u_cost + control_smoothness_cost(x_s, u_s) + map_obstacle_cost(x_s, map_data);
      if (extra_stage_cost_) {
        c += extra_stage_cost_(k, x_s, u_s, x_tar, map_);
      }
      return c;
    }

    inline Scalar total_terminal_cost(const state_t& x_s, const state_t& x_tar, const int8_t* map_data) const {
      const state_t err   = state_error(x_s, x_tar);
      const Scalar x_cost = is_QT_diag_ ? (err.array().square() * QT_cur_diag_.array()).sum() : (err.transpose() * QT_cur_ * err)(0, 0);
      Scalar c            = x_cost + map_obstacle_cost(x_s, map_data);
      if (extra_terminal_cost_) {
        c += extra_terminal_cost_(x_s, x_tar, map_);
      }
      return c;
    }

    void allocate_buffers(size_t N) {
      x_traj_.assign(N + 1, state_t::Zero());
      x_cand_.assign(N + 1, state_t::Zero());
      u_bar_.assign(N, control_t::Zero());
      u_cand_.assign(N, control_t::Zero());
      opt_path_.assign(N, state_t::Zero());

      fx_.assign(N, FxMat::Zero());
      fu_.assign(N, FuMat::Zero());
      lx_.assign(N, state_t::Zero());
      lu_.assign(N, control_t::Zero());
      lxx_.assign(N, StateMat::Zero());
      luu_.assign(N, ControlMat::Zero());

      k_ff_.assign(N, control_t::Zero());
      K_fb_.assign(N, GainMat::Zero());
    }

    void build_detour_seed(size_t N, const state_t& x_t, const state_t& x_tar, Scalar w_bias, Scalar v_scale, size_t bias_steps,
                           std::vector<control_t>& u_out) const {
      u_out.assign(N, control_t::Zero());
      if constexpr (DIM_U < 3) return;
      const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
      const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
      const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
      const Scalar dt         = static_cast<Scalar>(param_.dt);
      const Scalar max_v      = reverse_mode_ ? std::abs(VEL_MIN[0]) : std::abs(VEL_MAX[0]);
      const Scalar dir        = reverse_mode_ ? static_cast<Scalar>(-1.0) : static_cast<Scalar>(1.0);
      state_t x_sim           = x_t;
      for (size_t k = 0; k < N; ++k) {
        const Scalar dx = x_tar(ix) - x_sim(ix);
        const Scalar dy = x_tar(iy) - x_sim(iy);
        const Scalar d  = std::hypot(dx, dy);
        control_t u_k   = control_t::Zero();
        if (k < bias_steps) {
          u_k(2) = std::clamp(w_bias, VEL_MIN[2], VEL_MAX[2]);
          u_k(0) = std::clamp(dir * std::min(d, v_scale * max_v), VEL_MIN[0], VEL_MAX[0]);
        } else {
          Scalar tgt_yaw = std::atan2(dy, dx);
          if (reverse_mode_) tgt_yaw = common_utils::normalize_angle(tgt_yaw + static_cast<Scalar>(3.14159265358979323846));
          const Scalar e_yaw = common_utils::normalize_angle(tgt_yaw - x_sim(iyaw));
          u_k(2)             = std::clamp(static_cast<Scalar>(1.6) * e_yaw, VEL_MIN[2], VEL_MAX[2]);
          const Scalar align = std::max(static_cast<Scalar>(0.15), std::cos(e_yaw));
          u_k(0)             = std::clamp(dir * std::min(static_cast<Scalar>(0.6) * d, v_scale * max_v) * align, VEL_MIN[0], VEL_MAX[0]);
        }
        u_out[k] = u_k;
        x_sim    = f_(x_sim, u_k, dt);
        angle_normalize(x_sim);
      }
    }

    void build_ackermann_seed(size_t N, const state_t& x_t, const state_t& x_tar, Scalar steer_bias, Scalar v_bias_frac, size_t bias_steps,
                              bool use_reverse_follow, std::vector<control_t>& u_out) const {
      u_out.assign(N, control_t::Zero());
      if constexpr (DIM_U < 3) return;
      constexpr Scalar kPi    = static_cast<Scalar>(3.14159265358979323846);
      const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
      const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
      const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
      const Scalar dt         = static_cast<Scalar>(param_.dt);
      const Scalar v_fwd_max  = std::max(static_cast<Scalar>(0.0), VEL_MAX[0]);
      const Scalar v_rev_mag  = std::max(static_cast<Scalar>(0.0), -VEL_MIN[0]);
      state_t x_sim           = x_t;
      for (size_t k = 0; k < N; ++k) {
        const Scalar dx = x_tar(ix) - x_sim(ix);
        const Scalar dy = x_tar(iy) - x_sim(iy);
        const Scalar d  = std::hypot(dx, dy);
        control_t u_k   = control_t::Zero();
        if (k < bias_steps) {
          const Scalar v_cmd = (v_bias_frac >= static_cast<Scalar>(0.0)) ? (v_bias_frac * v_fwd_max) : (v_bias_frac * v_rev_mag);
          u_k(0)             = std::clamp(v_cmd, VEL_MIN[0], VEL_MAX[0]);
          u_k(2)             = std::clamp(steer_bias, VEL_MIN[2], VEL_MAX[2]);
        } else if (use_reverse_follow && v_rev_mag > static_cast<Scalar>(1e-3)) {
          // Pure Pursuit 後退追従（後輪軸基準：alpha_rev = atan2(dy, dx) - (yaw + pi), delta = atan2(-2*L*sin(alpha_rev), ld)）
          const Scalar alpha_rev = common_utils::normalize_angle(std::atan2(dy, dx) - (x_sim(iyaw) + kPi));
          const Scalar ld        = std::max(static_cast<Scalar>(0.45), d);
          const Scalar delta     = std::atan2(-static_cast<Scalar>(2.0) * wheelbase_ * std::sin(alpha_rev), ld);
          const Scalar v_mag     = std::min(static_cast<Scalar>(0.75) * d, static_cast<Scalar>(0.75) * v_rev_mag);
          u_k(0)                 = std::clamp(-v_mag, VEL_MIN[0], static_cast<Scalar>(0.0));
          u_k(2)                 = std::clamp(delta, VEL_MIN[2], VEL_MAX[2]);
        } else {
          // Pure Pursuit 前進追従
          const Scalar alpha = common_utils::normalize_angle(std::atan2(dy, dx) - x_sim(iyaw));
          const Scalar ld    = std::max(static_cast<Scalar>(0.45), d);
          const Scalar delta = std::atan2(static_cast<Scalar>(2.0) * wheelbase_ * std::sin(alpha), ld);
          const Scalar v_mag = std::min(static_cast<Scalar>(0.75) * d, static_cast<Scalar>(0.75) * v_fwd_max);
          u_k(0)             = std::clamp(v_mag, static_cast<Scalar>(0.0), VEL_MAX[0]);
          u_k(2)             = std::clamp(delta, VEL_MIN[2], VEL_MAX[2]);
        }
        u_out[k] = u_k;
        x_sim    = f_(x_sim, u_k, dt);
        angle_normalize(x_sim);
      }
    }

    Scalar min_sdf_along_traj(const std::vector<state_t>& traj) const {
      if (!has_obstacles_ || x_idx_ >= DIM_X || y_idx_ >= DIM_X) return static_cast<Scalar>(1e6);
      const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
      const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
      const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
      Scalar min_sd           = static_cast<Scalar>(1e6);
      for (size_t k = 1; k < traj.size(); ++k) {
        Scalar sd = static_cast<Scalar>(0.0), gx = static_cast<Scalar>(0.0), gy = static_cast<Scalar>(0.0);
        if (sample_sdf(static_cast<double>(traj[k](ix)), static_cast<double>(traj[k](iy)), sd, gx, gy)) {
          min_sd = std::min(min_sd, sd);
        }
        if (is_ackermann_ && yaw_idx_ < DIM_X) {
          const Scalar cy = std::cos(traj[k](iyaw));
          const Scalar sy = std::sin(traj[k](iyaw));
          if (sample_sdf(static_cast<double>(traj[k](ix) + wheelbase_ * cy), static_cast<double>(traj[k](iy) + wheelbase_ * sy), sd, gx, gy)) {
            min_sd = std::min(min_sd, sd);
          }
        }
      }
      return min_sd;
    }

    void init_control_sequence(size_t N, const state_t& x_t, const state_t& x_tar, bool obstacle_blocking) {
      if (!u_nominal_.empty()) {
        for (size_t k = 0; k < N; ++k) {
          u_bar_[k] = clamp(u_nominal_[std::min(k, u_nominal_.size() - 1)]);
        }
        u_nominal_.clear();
        return;
      }

      Scalar max_abs_u = static_cast<Scalar>(0.0);
      for (size_t k = 0; k < N; ++k) {
        u_bar_[k] = clamp(u_bar_[k]);
        max_abs_u = std::max(max_abs_u, u_bar_[k].cwiseAbs().maxCoeff());
      }

      if (is_holonomic_ || x_idx_ >= DIM_X || y_idx_ >= DIM_X || yaw_idx_ >= DIM_X) return;

      if constexpr (DIM_U >= 3) {
        // ウォームスタートの評価
        Scalar best_cost    = rollout(x_t, u_bar_, x_cand_, x_tar);
        Scalar warm_min_sdf = min_sdf_along_traj(x_cand_);

        if (is_ackermann_) {
          // アッカーマンは v=0 で d(theta)/d(delta)=0 の特異点があるため、低速・遮蔽・方向大ズレ時は常に非ゼロシード候補を評価
          Scalar max_abs_v = static_cast<Scalar>(0.0);
          for (size_t k = 0; k < N; ++k) max_abs_v = std::max(max_abs_v, std::abs(u_bar_[k](0)));
          const bool need_seed = (max_abs_v < static_cast<Scalar>(0.03)) || obstacle_blocking || (warm_min_sdf < d_safe_) || reverse_mode_;
          if (!need_seed) return;

          Scalar threshold = (max_abs_v >= static_cast<Scalar>(0.03) && warm_min_sdf >= static_cast<Scalar>(0.15))
                                 ? (best_cost * static_cast<Scalar>(0.95))
                                 : best_cost;

          std::vector<control_t> best_u = u_bar_;
          std::vector<control_t> trial_u;
          const Scalar s_hi  = std::max(std::abs(VEL_MAX[2]), std::abs(VEL_MIN[2]));
          const size_t half  = std::max<size_t>(4, N / 2);
          const size_t thrd  = std::max<size_t>(3, N / 3);
          const bool can_rev = (VEL_MIN[0] < static_cast<Scalar>(-1e-3));

          struct AckSeedSpec {
            Scalar steer_bias;
            Scalar v_bias_frac;
            size_t steps;
            bool rev_follow;
          };
          std::vector<AckSeedSpec> specs = {
              {static_cast<Scalar>(0.0), static_cast<Scalar>(0.75), 0, false},           // Pure Pursuit 前進
              {static_cast<Scalar>(0.55) * s_hi, static_cast<Scalar>(0.70), half, false}, // 左中カーブ前進
              {static_cast<Scalar>(-0.55) * s_hi, static_cast<Scalar>(0.70), half, false}, // 右中カーブ前進
              {static_cast<Scalar>(0.95) * s_hi, static_cast<Scalar>(0.55), half, false}, // 左フルステア前進
              {static_cast<Scalar>(-0.95) * s_hi, static_cast<Scalar>(0.55), half, false}, // 右フルステア前進
          };
          if (can_rev) {
            specs.push_back({static_cast<Scalar>(0.0), static_cast<Scalar>(-0.65), 0, true});            // Pure Pursuit 後退
            specs.push_back({static_cast<Scalar>(0.85) * s_hi, static_cast<Scalar>(-0.65), thrd, false}); // 3-pt 切り返し（左ステア後退→前進）
            specs.push_back({static_cast<Scalar>(-0.85) * s_hi, static_cast<Scalar>(-0.65), thrd, false}); // 3-pt 切り返し（右ステア後退→前進）
            specs.push_back({static_cast<Scalar>(0.85) * s_hi, static_cast<Scalar>(-0.65), half, false}); // 長め切り返し（左）
            specs.push_back({static_cast<Scalar>(-0.85) * s_hi, static_cast<Scalar>(-0.65), half, false}); // 長め切り返し（右）
          }

          for (const auto& sp : specs) {
            build_ackermann_seed(N, x_t, x_tar, sp.steer_bias, sp.v_bias_frac, sp.steps, sp.rev_follow, trial_u);
            const Scalar c = rollout(x_t, trial_u, x_cand_, x_tar);
            if (std::isfinite(c) && c < threshold) {
              threshold = c;
              best_cost = c;
              best_u    = trial_u;
            }
          }
          u_bar_.swap(best_u);
          return;
        }

        const bool need_seed = (max_abs_u < static_cast<Scalar>(1e-3)) || obstacle_blocking || (warm_min_sdf < d_safe_);
        if (!need_seed) return;

        // ウォームスタートが十分安全な場合は左右チャタリング防止のため 5% のヒステリシス優遇を付与
        Scalar threshold = (max_abs_u >= static_cast<Scalar>(1e-3) && warm_min_sdf >= static_cast<Scalar>(0.15))
                               ? (best_cost * static_cast<Scalar>(0.95))
                               : best_cost;

        std::vector<control_t> best_u = u_bar_;
        std::vector<control_t> trial_u;
        const Scalar w_hi = std::max(std::abs(VEL_MAX[2]), std::abs(VEL_MIN[2]));
        const size_t half = std::max<size_t>(4, N / 2);
        const size_t thrd = std::max<size_t>(3, N / 3);

        struct SeedSpec {
          Scalar w_bias;
          Scalar v_scale;
          size_t steps;
        };
        const std::array<SeedSpec, 7> specs = {{
            {static_cast<Scalar>(0.0), static_cast<Scalar>(0.65), 0},
            {static_cast<Scalar>(0.55) * w_hi, static_cast<Scalar>(0.65), half},
            {static_cast<Scalar>(-0.55) * w_hi, static_cast<Scalar>(0.65), half},
            {static_cast<Scalar>(0.95) * w_hi, static_cast<Scalar>(0.45), half},
            {static_cast<Scalar>(-0.95) * w_hi, static_cast<Scalar>(0.45), half},
            {static_cast<Scalar>(1.0) * w_hi, static_cast<Scalar>(0.10), thrd},
            {static_cast<Scalar>(-1.0) * w_hi, static_cast<Scalar>(0.10), thrd},
        }};

        for (const auto& sp : specs) {
          build_detour_seed(N, x_t, x_tar, sp.w_bias, sp.v_scale, sp.steps, trial_u);
          const Scalar c = rollout(x_t, trial_u, x_cand_, x_tar);
          if (std::isfinite(c) && c < threshold) {
            threshold = c;
            best_cost = c;
            best_u    = trial_u;
          }
        }
        u_bar_.swap(best_u);
      }
    }

    Scalar rollout(const state_t& x0, const std::vector<control_t>& u_seq, std::vector<state_t>& x_out, const state_t& x_tar) const {
      const size_t N         = param_.T;
      const Scalar dt        = static_cast<Scalar>(param_.dt);
      const int8_t* map_data = (map_ && map_w_ > 0 && map_h_ > 0) ? map_->data.data() : nullptr;
      x_out[0]               = x0;
      Scalar total           = static_cast<Scalar>(0.0);
      for (size_t k = 0; k < N; ++k) {
        total += total_stage_cost(k, x_out[k], u_seq[k], x_tar, map_data);
        x_out[k + 1] = f_(x_out[k], u_seq[k], dt);
        angle_normalize(x_out[k + 1]);
      }
      total += total_terminal_cost(x_out[N], x_tar, map_data);
      return total;
    }

    Scalar forward_line_search(const state_t& x0, const state_t& x_tar, size_t N, Scalar alpha, Scalar cost_limit,
                               std::vector<control_t>& u_out, std::vector<state_t>& x_out) const {
      const Scalar dt        = static_cast<Scalar>(param_.dt);
      const int8_t* map_data = (map_ && map_w_ > 0 && map_h_ > 0) ? map_->data.data() : nullptr;
      const bool early_abort = non_negative_costs_ && !extra_stage_cost_ && !extra_terminal_cost_;
      x_out[0]               = x0;
      Scalar total           = static_cast<Scalar>(0.0);
      for (size_t k = 0; k < N; ++k) {
        const state_t dx   = state_error(x_out[k], x_traj_[k]);
        const control_t du = alpha * k_ff_[k] + K_fb_[k] * dx;
        u_out[k]           = clamp(u_bar_[k] + du);
        total += total_stage_cost(k, x_out[k], u_out[k], x_tar, map_data);
        if (early_abort && total >= cost_limit) {
          return total;
        }
        x_out[k + 1] = f_(x_out[k], u_out[k], dt);
        angle_normalize(x_out[k + 1]);
      }
      total += total_terminal_cost(x_out[N], x_tar, map_data);
      return total;
    }

    void linearize_trajectory(size_t N) {
      const Scalar eps        = static_cast<Scalar>(param_.ilqr.fd_eps);
      const Scalar inv_eps    = static_cast<Scalar>(1.0) / eps;
      const Scalar dt         = static_cast<Scalar>(param_.dt);
      const int8_t* map_data  = (map_ && map_w_ > 0 && map_h_ > 0) ? map_->data.data() : nullptr;
      StateMat base_lxx       = static_cast<Scalar>(2.0) * Q_cur_;
      ControlMat base_luu     = static_cast<Scalar>(2.0) * R_mat_;
      base_lux_.setZero();

      const Scalar w_du2 = static_cast<Scalar>(2.0) * u_diff_weight_;
      std::array<bool, DIM_U> fixed_u{};
      for (size_t j = 0; j < DIM_U; ++j) {
        fixed_u[j]            = (VEL_MIN[j] >= VEL_MAX[j]);
        const Eigen::Index ij = static_cast<Eigen::Index>(j);
        if (fixed_u[j]) {
          base_luu.row(ij).setZero();
          base_luu.col(ij).setZero();
          base_luu(ij, ij) = static_cast<Scalar>(1.0);
        } else if (u_diff_weight_ > static_cast<Scalar>(0.0) && vel_state_idx_[j] < DIM_X) {
          const Eigen::Index iv = static_cast<Eigen::Index>(vel_state_idx_[j]);
          base_lxx(iv, iv) += w_du2;
          base_luu(ij, ij) += w_du2;
          base_lux_(ij, iv) = -w_du2;
        }
      }

      const bool use_omp = (param_.num_threads > 1) && (!dynamics_jac_ ? (N >= 16) : (map_data != nullptr && N >= 64));

#pragma omp parallel for schedule(static) num_threads(param_.num_threads) if (use_omp)
      for (size_t k = 0; k < N; ++k) {
        const state_t& xk   = x_traj_[k];
        const control_t& uk = u_bar_[k];

        // 1. 運動学ヤコビアン fx, fu
        if (dynamics_jac_) {
          dynamics_jac_(xk, uk, dt, fx_[k], fu_[k]);
        } else {
          const state_t f0 = f_(xk, uk, dt);
          for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(DIM_X); ++i) {
            state_t xp = xk;
            xp(i) += eps;
            state_t df = f_(xp, uk, dt) - f0;
            angle_normalize(df);
            fx_[k].col(i) = df * inv_eps;
          }
          for (Eigen::Index j = 0; j < static_cast<Eigen::Index>(DIM_U); ++j) {
            if (fixed_u[static_cast<size_t>(j)]) {
              fu_[k].col(j).setZero();
              continue;
            }
            control_t up = uk;
            up(j) += eps;
            state_t df = f_(xk, up, dt) - f0;
            angle_normalize(df);
            fu_[k].col(j) = df * inv_eps;
          }
        }

        // 2. 二次コスト e^T Q e + u^T R u の勾配・ヘッセ
        const state_t err = state_error(xk, x_tar_cur_);
        state_t grad_x    = is_Q_diag_ ? state_t(static_cast<Scalar>(2.0) * Q_cur_diag_.cwiseProduct(err))
                                       : state_t(static_cast<Scalar>(2.0) * (Q_cur_ * err));
        control_t grad_u  = is_R_diag_ ? control_t(static_cast<Scalar>(2.0) * R_diag_.cwiseProduct(uk))
                                       : control_t(static_cast<Scalar>(2.0) * (R_mat_ * uk));
        StateMat hess_xx  = base_lxx;

        // 2b. 入力変化率コスト w_du * (u_k - v_k)^2 の勾配
        if (u_diff_weight_ > static_cast<Scalar>(0.0)) {
          for (size_t j = 0; j < DIM_U; ++j) {
            if (fixed_u[j] || vel_state_idx_[j] >= DIM_X) continue;
            const Eigen::Index ij = static_cast<Eigen::Index>(j);
            const Eigen::Index iv = static_cast<Eigen::Index>(vel_state_idx_[j]);
            const Scalar diff     = uk(ij) - xk(iv);
            grad_u(ij) += w_du2 * diff;
            grad_x(iv) -= w_du2 * diff;
          }
        }

        // 3. 障害物コストの勾配・Gauss-Newton ヘッセ
        add_map_obstacle_derivatives(xk, map_data, grad_x, hess_xx);

        // 4. カスタム追加ステージコスト（指定時のみ）
        if (extra_stage_cost_) {
          const Scalar c_ext0 = extra_stage_cost_(k, xk, uk, x_tar_cur_, map_);
          state_t grad_ext_x  = state_t::Zero();
          for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(DIM_X); ++i) {
            state_t xp = xk;
            xp(i) += eps;
            grad_ext_x(i) = (extra_stage_cost_(k, xp, uk, x_tar_cur_, map_) - c_ext0) * inv_eps;
          }
          grad_x += grad_ext_x;
          hess_xx += grad_ext_x * grad_ext_x.transpose();

          for (Eigen::Index j = 0; j < static_cast<Eigen::Index>(DIM_U); ++j) {
            if (fixed_u[static_cast<size_t>(j)]) continue;
            control_t up = uk;
            up(j) += eps;
            grad_u(j) += (extra_stage_cost_(k, xk, up, x_tar_cur_, map_) - c_ext0) * inv_eps;
          }
        }

        // 固定入力軸（例: 対向二輪の vy）の数値安定化
        for (size_t j = 0; j < DIM_U; ++j) {
          if (fixed_u[j]) {
            const Eigen::Index ij = static_cast<Eigen::Index>(j);
            fu_[k].col(ij).setZero();
            grad_u(ij) = static_cast<Scalar>(0.0);
          }
        }

        lx_[k]  = grad_x;
        lu_[k]  = grad_u;
        lxx_[k] = hess_xx;
        luu_[k] = base_luu;
      }
    }

    bool backward_pass(size_t N, Scalar reg) {
      const state_t& xN      = x_traj_[N];
      const state_t err_N    = state_error(xN, x_tar_cur_);
      const int8_t* map_data = (map_ && map_w_ > 0 && map_h_ > 0) ? map_->data.data() : nullptr;

      state_t Vx   = is_QT_diag_ ? state_t(static_cast<Scalar>(2.0) * QT_cur_diag_.cwiseProduct(err_N))
                                 : state_t(static_cast<Scalar>(2.0) * (QT_cur_ * err_N));
      StateMat Vxx = static_cast<Scalar>(2.0) * QT_cur_;

      add_map_obstacle_derivatives(xN, map_data, Vx, Vxx);

      if (extra_terminal_cost_) {
        const Scalar eps     = static_cast<Scalar>(param_.ilqr.fd_eps);
        const Scalar inv_eps = static_cast<Scalar>(1.0) / eps;
        const Scalar cf0     = extra_terminal_cost_(xN, x_tar_cur_, map_);
        state_t grad_ext_x   = state_t::Zero();
        for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(DIM_X); ++i) {
          state_t xp = xN;
          xp(i) += eps;
          grad_ext_x(i) = (extra_terminal_cost_(xp, x_tar_cur_, map_) - cf0) * inv_eps;
        }
        Vx += grad_ext_x;
        Vxx += grad_ext_x * grad_ext_x.transpose();
      }

      const ControlMat reg_eye   = ControlMat::Identity() * reg;
      constexpr Scalar kBoundEps = static_cast<Scalar>(1e-6);

      for (size_t idx = N; idx > 0; --idx) {
        const size_t k = idx - 1;

        const state_t qx   = lx_[k] + fx_[k].transpose() * Vx;
        const control_t qu = lu_[k] + fu_[k].transpose() * Vx;

        // 共通項 Vxx * fx_[k], Vxx * fu_[k] を再利用して行列積を削減
        const StateMat Vxx_fx = Vxx * fx_[k];
        const FuMat Vxx_fu    = Vxx * fu_[k];

        const StateMat qxx   = lxx_[k] + fx_[k].transpose() * Vxx_fx;
        const ControlMat quu = luu_[k] + fu_[k].transpose() * Vxx_fu + reg_eye;
        const LuxMat qux     = base_lux_ + fu_[k].transpose() * Vxx_fx;

        // Box-iLQR: 上下限に張り付いた自由度を検出し、残りの自由軸に対して厳密に解く
        bool any_box_clamped = false;
        std::array<bool, DIM_U> box_clamped{};
        for (size_t j = 0; j < DIM_U; ++j) {
          if (VEL_MIN[j] >= VEL_MAX[j]) continue;
          const Eigen::Index ij = static_cast<Eigen::Index>(j);
          if ((u_bar_[k](ij) <= VEL_MIN[j] + kBoundEps && qu(ij) > static_cast<Scalar>(0.0)) ||
              (u_bar_[k](ij) >= VEL_MAX[j] - kBoundEps && qu(ij) < static_cast<Scalar>(0.0))) {
            box_clamped[j]  = true;
            any_box_clamped = true;
          }
        }

        if (!any_box_clamped) {
          Eigen::LLT<ControlMat> llt(quu);
          if (llt.info() != Eigen::Success) {
            return false;
          }
          k_ff_[k] = -llt.solve(qu);
          K_fb_[k] = -llt.solve(qux);

          // quu * k_ff = -qu, quu * K_fb = -qux より代数的に簡約
          Vx  = qx + qux.transpose() * k_ff_[k];
          Vxx = qxx + qux.transpose() * K_fb_[k];
        } else {
          ControlMat quu_mod = quu;
          control_t qu_mod   = qu;
          LuxMat qux_mod     = qux;
          for (size_t j = 0; j < DIM_U; ++j) {
            if (!box_clamped[j]) continue;
            const Eigen::Index ij = static_cast<Eigen::Index>(j);
            quu_mod.row(ij).setZero();
            quu_mod.col(ij).setZero();
            quu_mod(ij, ij) = static_cast<Scalar>(1.0);
            qu_mod(ij)      = static_cast<Scalar>(0.0);
            qux_mod.row(ij).setZero();
          }

          Eigen::LLT<ControlMat> llt(quu_mod);
          if (llt.info() != Eigen::Success) {
            return false;
          }
          k_ff_[k] = -llt.solve(qu_mod);
          K_fb_[k] = -llt.solve(qux_mod);

          // クランプ時は一般形（Joseph 形）で価値関数を更新
          Vx  = qx + K_fb_[k].transpose() * (quu * k_ff_[k] + qu) + qux.transpose() * k_ff_[k];
          Vxx = qxx + K_fb_[k].transpose() * (quu * K_fb_[k] + qux) + qux.transpose() * K_fb_[k];
        }
        Vxx = static_cast<Scalar>(0.5) * (Vxx + Vxx.transpose());
      }

      return true;
    }

    param_t<DIM_U, DIM_X> param_;
    DynamicsFn f_;
    StageCostFn extra_stage_cost_;
    TerminalCostFn extra_terminal_cost_;
    DynamicsJacFn dynamics_jac_;

    StateMat Q_mat_;
    ControlMat R_mat_;
    StateMat QT_mat_;
    StateMat Q_cur_;
    StateMat QT_cur_;
    state_t Q_diag_;
    control_t R_diag_;
    state_t QT_diag_;
    state_t Q_cur_diag_;
    state_t QT_cur_diag_;
    LuxMat base_lux_         = LuxMat::Zero();
    bool is_Q_diag_          = false;
    bool is_R_diag_          = false;
    bool is_QT_diag_         = false;
    bool non_negative_costs_ = false;
    Scalar u_diff_weight_    = static_cast<Scalar>(20.0);
    Scalar wheelbase_        = static_cast<Scalar>(0.54);
    bool is_ackermann_       = false;
    bool is_holonomic_       = false;

    std::shared_ptr<ext::GridMap> map_;
    Scalar map_resolution_ = static_cast<Scalar>(0.05);
    Scalar inv_2h_         = static_cast<Scalar>(10.0);
    double map_inv_res_    = 20.0;
    double map_origin_x_   = 0.0;
    double map_origin_y_   = 0.0;
    double map_origin_ix_  = 0.0;
    double map_origin_iy_  = 0.0;
    int map_w_             = 0;
    int map_h_             = 0;
    int step_cells_        = 1;
    bool has_obstacles_    = false;
    Scalar d_safe_         = static_cast<Scalar>(0.45);
    std::vector<float> sdf_;
    Scalar obstacle_cost_  = static_cast<Scalar>(2000.0);
    std::array<Scalar, 101> obs_level_lut_{};

    size_t x_idx_          = 3;
    size_t y_idx_          = 4;
    size_t yaw_idx_        = 5;
    std::array<size_t, DIM_U> vel_state_idx_{};
    bool in_terminal_zone_ = false;
    bool reverse_mode_     = false;
    bool has_prev_goal_    = false;
    Scalar prev_goal_x_    = static_cast<Scalar>(0.0);
    Scalar prev_goal_y_    = static_cast<Scalar>(0.0);

    std::vector<control_t> u_nominal_;
    std::vector<size_t> angle_index_;
    std::array<Scalar, DIM_U> VEL_MAX;
    std::array<Scalar, DIM_U> VEL_MIN;

    state_t x_tar_cur_ = state_t::Zero();
    Scalar solve_time_ = static_cast<Scalar>(0.0);

    std::vector<state_t> x_traj_;
    std::vector<state_t> x_cand_;
    std::vector<control_t> u_bar_;
    std::vector<control_t> u_cand_;
    std::vector<state_t> opt_path_;
    std::vector<std::vector<state_t>> empty_sample_path_;
    std::vector<Scalar> cost_history_;

    std::vector<FxMat> fx_;
    std::vector<FuMat> fu_;
    std::vector<state_t> lx_;
    std::vector<control_t> lu_;
    std::vector<StateMat> lxx_;
    std::vector<ControlMat> luu_;

    std::vector<control_t> k_ff_;
    std::vector<GainMat> K_fb_;
  };

} // namespace mpc_navigation
