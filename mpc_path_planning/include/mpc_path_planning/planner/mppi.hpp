#pragma once
// std
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <unordered_map>
#include <vector>
// OpenMP
#include <omp.h>
// Eigen
#include <Eigen/Dense>
// spdlog
#include <spdlog/spdlog.h>
//
#include "base_path_planner.hpp"
#include "common_utils/common_utils.hpp"
#include "param.hpp"

namespace mpc_navigation {

  template <const size_t DIM_U, const size_t DIM_X, typename Scalar = double>
  class MPPIPathPlanner : public BasePathPlanner<DIM_U, DIM_X, Scalar> {
  public:
    using control_t  = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::control_t;
    using state_t    = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::state_t;
    using DynamicsFn = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::DynamicsFn;

  private:
    using StateMat   = Eigen::Matrix<Scalar, DIM_X, DIM_X>;
    using ControlMat = Eigen::Matrix<Scalar, DIM_U, DIM_U>;

    std::shared_ptr<ext::GridMap> map_;
    DynamicsFn f_;
    const param_t<DIM_U, DIM_X> param_;
    std::vector<size_t> angle_index_;
    size_t x_idx_   = 3;
    size_t y_idx_   = 4;
    size_t yaw_idx_ = 5;

    Scalar gamma_;
    Scalar inv_lambda_;
    Scalar eta_max_;
    bool lambda_auto_tuning_;
    Scalar solve_time_ = static_cast<Scalar>(0.0);
    std::array<Scalar, 101> obs_cost_lut_{};

    // GridMap 高速参照用キャッシュ
    double map_inv_res_   = 20.0;
    double map_origin_ix_ = 0.0;
    double map_origin_iy_ = 0.0;
    int map_w_            = 0;
    int map_h_            = 0;

    StateMat Q_mat_;
    ControlMat R_mat_;
    StateMat QT_mat_;
    state_t Q_diag_;
    control_t R_diag_;
    state_t QT_diag_;
    bool is_Q_diag_  = false;
    bool is_R_diag_  = false;
    bool is_QT_diag_ = false;

    ControlMat inv_sigma_;
    ControlMat gamma_inv_sigma_T_;
    ControlMat sigma_chol_L_;
    control_t sigma_sqrt_diag_;
    bool is_sigma_diag_ = false;

    std::array<Scalar, DIM_U> VEL_MAX;
    std::array<Scalar, DIM_U> VEL_MIN;
    std::vector<control_t> u_, u_pre_, u_nominal_;
    std::vector<control_t> u_cost_coeff_;
    std::vector<control_t> w_epsilon_;
    std::vector<control_t> ma_prefix_;
    std::vector<state_t> opt_path_;
    std::vector<std::vector<state_t>> sample_path_;
    std::vector<control_t> epsilon_flat_; // K * T contiguous layout
    std::vector<Scalar> weight_;
    std::vector<Scalar> cost_;

    // スレッドごとに独立した乱数生成器（OpenMP 並列時のデータ競合・キャッシュ競合を防止）
    std::vector<std::mt19937_64> thread_rngs_;

    template <typename Mat>
    static bool is_diagonal_matrix(const Mat& m) {
      Mat off_diag = m;
      off_diag.diagonal().setZero();
      return off_diag.isZero(static_cast<Scalar>(1e-12));
    }

    inline void angle_normalize(state_t& x) const {
      if (!param_.angle_normalization) return;
      for (const size_t index : angle_index_) {
        x(static_cast<Eigen::Index>(index)) = common_utils::normalize_angle(x(static_cast<Eigen::Index>(index)));
      }
    }

    inline control_t clamp(const control_t& v) const {
      control_t res;
      for (size_t i = 0; i < DIM_U; ++i) {
        res(static_cast<Eigen::Index>(i)) = std::clamp(v(static_cast<Eigen::Index>(i)), VEL_MIN[i], VEL_MAX[i]);
      }
      return res;
    }

    inline control_t sample_noise(std::mt19937_64& rng, std::normal_distribution<Scalar>& dist) const {
      control_t n;
      for (size_t i = 0; i < DIM_U; ++i) {
        n(static_cast<Eigen::Index>(i)) = dist(rng);
      }
      if (is_sigma_diag_) {
        return n.cwiseProduct(sigma_sqrt_diag_);
      }
      return sigma_chol_L_ * n;
    }

    inline Scalar map_obstacle_cost(const state_t& x_s, const int8_t* map_data) const {
      if (!map_data || x_idx_ >= DIM_X || y_idx_ >= DIM_X) return static_cast<Scalar>(0.0);
      const int gx = static_cast<int>(std::lround(static_cast<double>(x_s(static_cast<Eigen::Index>(x_idx_))) * map_inv_res_ + map_origin_ix_));
      const int gy = static_cast<int>(std::lround(static_cast<double>(x_s(static_cast<Eigen::Index>(y_idx_))) * map_inv_res_ + map_origin_iy_));
      if (gx < 0 || gx >= map_w_ || gy < 0 || gy >= map_h_) return static_cast<Scalar>(0.0);
      const int8_t raw = map_data[static_cast<size_t>(gy) * static_cast<size_t>(map_w_) + static_cast<size_t>(gx)];
      if (raw <= 0) return static_cast<Scalar>(0.0);
      return obs_cost_lut_[static_cast<size_t>(raw <= 100 ? raw : 100)];
    }

    inline Scalar C(const state_t& x_s, const control_t& u_s, const state_t& x_tar, const int8_t* map_data) const {
      state_t diff_x = x_s - x_tar;
      angle_normalize(diff_x);
      Scalar stage_cost = is_Q_diag_ ? (diff_x.array().square() * Q_diag_.array()).sum() : (diff_x.transpose() * Q_mat_ * diff_x)(0, 0);
      stage_cost += is_R_diag_ ? (u_s.array().square() * R_diag_.array()).sum() : (u_s.transpose() * R_mat_ * u_s)(0, 0);
      stage_cost += map_obstacle_cost(x_s, map_data);
      return stage_cost;
    }

    inline Scalar phi(const state_t& x_s, const state_t& x_tar, const int8_t* map_data) const {
      state_t diff_x = x_s - x_tar;
      angle_normalize(diff_x);
      Scalar terminal_cost = is_QT_diag_ ? (diff_x.array().square() * QT_diag_.array()).sum() : (diff_x.transpose() * QT_mat_ * diff_x)(0, 0);
      terminal_cost += map_obstacle_cost(x_s, map_data);
      return terminal_cost;
    }

    void calc_weight(const std::vector<Scalar>& s) {
      const size_t K   = param_.mppi.K;
      const Scalar rho = *std::min_element(s.begin(), s.end());
      Scalar eta       = static_cast<Scalar>(0.0);
      for (size_t i = 0; i < K; ++i) {
        const Scalar w = std::exp(-inv_lambda_ * (s[i] - rho));
        weight_[i]     = w;
        eta += w;
      }
      if (lambda_auto_tuning_) {
        Scalar lambda = static_cast<Scalar>(param_.mppi.lambda);
        if (eta > eta_max_) {
          eta_max_ = eta;
          lambda *= static_cast<Scalar>(0.9);
        } else if (eta < eta_max_) {
          lambda *= static_cast<Scalar>(1.2);
        }
        const Scalar next_inv_lambda = static_cast<Scalar>(1.0) / lambda;
        if (next_inv_lambda != inv_lambda_) {
          inv_lambda_ = next_inv_lambda;
          eta         = static_cast<Scalar>(0.0);
          for (size_t i = 0; i < K; ++i) {
            const Scalar w = std::exp(-inv_lambda_ * (s[i] - rho));
            weight_[i]     = w;
            eta += w;
          }
        }
      }
      const Scalar inv_eta = (eta > static_cast<Scalar>(0.0)) ? (static_cast<Scalar>(1.0) / eta) : static_cast<Scalar>(0.0);
      for (size_t i = 0; i < K; ++i) {
        weight_[i] *= inv_eta;
      }
    }

    // 累積和を用いた O(T) 移動平均（ヒープ確保なし）
    void moving_average_inplace(std::vector<control_t>& xx, size_t window_size) {
      const size_t n = xx.size();
      if (n == 0) return;
      window_size        = std::max<size_t>(1, std::min(window_size, n));
      const Scalar w_val = static_cast<Scalar>(1.0) / static_cast<Scalar>(window_size);
      const size_t pad   = window_size / 2;

      ma_prefix_[0].setZero();
      for (size_t i = 0; i < n; ++i) {
        ma_prefix_[i + 1] = ma_prefix_[i] + xx[i];
      }
      for (size_t i = 0; i < n; ++i) {
        const size_t lo = (i > pad) ? (i - pad) : 0;
        const size_t hi = std::min(n, i + window_size - pad);
        xx[i]           = (ma_prefix_[hi] - ma_prefix_[lo]) * w_val;
      }
    }

  public:
    MPPIPathPlanner(const param_t<DIM_U, DIM_X>& param, DynamicsFn f)
        : f_(std::move(f)), param_(param), lambda_auto_tuning_(param.mppi.lambda_auto_tuning) {
      gamma_ = static_cast<Scalar>(param_.mppi.lambda) * (static_cast<Scalar>(1.0) - static_cast<Scalar>(param_.mppi.alpha));

      const Scalar inv_wall  = static_cast<Scalar>(1.0) / static_cast<Scalar>(ext::GridMap::WALL_VALUE);
      const Scalar min_v     = static_cast<Scalar>(param_.min_cost_map_value);
      const Scalar max_v     = static_cast<Scalar>(param_.max_cost_map_value);
      const Scalar obs_cost  = static_cast<Scalar>(param_.obstacle_cost);
      for (size_t v = 0; v <= 100; ++v) {
        if (param_.use_cost_map) {
          Scalar obs = static_cast<Scalar>(v) * inv_wall;
          if (obs <= min_v) {
            obs_cost_lut_[v] = static_cast<Scalar>(0.0);
          } else if (obs >= max_v) {
            obs_cost_lut_[v] = obs_cost;
          } else {
            obs_cost_lut_[v] = obs_cost * obs;
          }
        } else {
          obs_cost_lut_[v] = (static_cast<int>(v) > static_cast<int>(ext::GridMap::WALL_VALUE - 1)) ? obs_cost : static_cast<Scalar>(0.0);
        }
      }

      Q_mat_      = param_.Q.template cast<Scalar>();
      R_mat_      = param_.R.template cast<Scalar>();
      QT_mat_     = param_.Q_T.template cast<Scalar>();
      Q_diag_     = Q_mat_.diagonal();
      R_diag_     = R_mat_.diagonal();
      QT_diag_    = QT_mat_.diagonal();
      is_Q_diag_  = is_diagonal_matrix(Q_mat_);
      is_R_diag_  = is_diagonal_matrix(R_mat_);
      is_QT_diag_ = is_diagonal_matrix(QT_mat_);

      epsilon_flat_.assign(param_.mppi.K * param_.T, control_t::Zero());
      sample_path_.resize(param_.mppi.K, std::vector<state_t>(param_.T, state_t::Zero()));
      cost_.assign(param_.mppi.K, static_cast<Scalar>(0.0));
      weight_.assign(param_.mppi.K, static_cast<Scalar>(0.0));

      u_.assign(param_.T, control_t::Zero());
      u_pre_        = u_;
      u_nominal_    = u_;
      u_cost_coeff_.assign(param_.T, control_t::Zero());
      w_epsilon_.assign(param_.T, control_t::Zero());
      ma_prefix_.assign(param_.T + 1, control_t::Zero());
      opt_path_.assign(param_.T, state_t::Zero());

      VEL_MIN.fill(static_cast<Scalar>(-1.0));
      VEL_MAX.fill(static_cast<Scalar>(1.0));

      const auto sigma_mat = param_.mppi.sigma.template cast<Scalar>();
      inv_sigma_           = sigma_mat.inverse();
      gamma_inv_sigma_T_   = gamma_ * inv_sigma_.transpose();
      is_sigma_diag_       = is_diagonal_matrix(sigma_mat);
      if (is_sigma_diag_) {
        sigma_sqrt_diag_ = sigma_mat.diagonal().cwiseSqrt();
        sigma_chol_L_    = sigma_sqrt_diag_.asDiagonal();
      } else {
        Eigen::LLT<ControlMat> llt(sigma_mat);
        sigma_chol_L_ = llt.matrixL();
      }

      inv_lambda_ = static_cast<Scalar>(1.0) / static_cast<Scalar>(param_.mppi.lambda);
      eta_max_    = static_cast<Scalar>(0.0);

      x_idx_   = param_.index("x");
      y_idx_   = param_.index("y");
      yaw_idx_ = param_.index("yaw");
      if (x_idx_ == static_cast<size_t>(-1) && DIM_X >= 5) x_idx_ = 3;
      if (y_idx_ == static_cast<size_t>(-1) && DIM_X >= 5) y_idx_ = 4;
      if (yaw_idx_ == static_cast<size_t>(-1) && DIM_X >= 6) yaw_idx_ = 5;

      if (param_.angle_normalization) {
        const std::array<std::string, 3> keys = {"roll", "pitch", "yaw"};
        for (const auto& k : keys) {
          const size_t idx = param_.index(k);
          if (idx != static_cast<size_t>(-1) && idx < DIM_X) {
            angle_index_.push_back(idx);
          }
        }
      }

      const size_t n_rngs = static_cast<size_t>(std::max(1, std::max(param_.num_threads, omp_get_max_threads())));
      std::random_device rd;
      thread_rngs_.reserve(n_rngs);
      for (size_t i = 0; i < n_rngs; ++i) {
        std::seed_seq seq{rd(), rd(), static_cast<unsigned int>(i + 1)};
        thread_rngs_.emplace_back(seq);
      }
    }

    std::string name() const override { return "mppi"; }

    void set_u_limit(std::array<Scalar, DIM_U> min, std::array<Scalar, DIM_U> max) override {
      VEL_MIN = min;
      VEL_MAX = max;
    }

    void set_map(const ext::GridMap& map) override {
      map_ = std::make_shared<ext::GridMap>(map);
      if (map_->info.resolution > 1e-9 && map_->info.width > 0 && map_->info.height > 0 &&
          map_->data.size() >= static_cast<size_t>(map_->info.width) * static_cast<size_t>(map_->info.height)) {
        map_inv_res_   = 1.0 / map_->info.resolution;
        map_origin_ix_ = std::round(-map_->info.origin.x() * map_inv_res_);
        map_origin_iy_ = std::round(-map_->info.origin.y() * map_inv_res_);
        map_w_         = static_cast<int>(map_->info.width);
        map_h_         = static_cast<int>(map_->info.height);
      } else {
        map_w_ = 0;
        map_h_ = 0;
      }
    }

    void set_nominal_sequence(const std::vector<control_t>& u) override { u_nominal_ = u; }

    void reset() override {
      std::fill(u_.begin(), u_.end(), control_t::Zero());
      std::fill(u_pre_.begin(), u_pre_.end(), control_t::Zero());
      std::fill(u_nominal_.begin(), u_nominal_.end(), control_t::Zero());
      std::fill(opt_path_.begin(), opt_path_.end(), state_t::Zero());
      inv_lambda_ = static_cast<Scalar>(1.0) / static_cast<Scalar>(param_.mppi.lambda);
      eta_max_    = static_cast<Scalar>(0.0);
    }

    std::vector<control_t> solve(state_t x_t, state_t x_tar) override {
      const double ts = omp_get_wtime();
      const size_t K  = param_.mppi.K;
      const size_t T  = param_.T;
      if (K == 0 || T == 0) {
        solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
        return {};
      }

      angle_normalize(x_t);
      u_ = u_pre_;

      if (!param_.holonomic && x_idx_ < DIM_X && y_idx_ < DIM_X && yaw_idx_ < DIM_X) {
        const Scalar dx = x_tar(static_cast<Eigen::Index>(x_idx_)) - x_t(static_cast<Eigen::Index>(x_idx_));
        const Scalar dy = x_tar(static_cast<Eigen::Index>(y_idx_)) - x_t(static_cast<Eigen::Index>(y_idx_));
        if (std::hypot(dx, dy) >= static_cast<Scalar>(param_.terminal_distance)) {
          x_tar(static_cast<Eigen::Index>(yaw_idx_)) = std::atan2(dy, dx);
        }
      }

      // k に依存しない gamma * inv_sigma^T * (u_[t] - u_nominal_[t]) を事前計算
      for (size_t t = 0; t < T; ++t) {
        const control_t u_nom_t = (t < u_nominal_.size()) ? u_nominal_[t] : control_t::Zero();
        u_cost_coeff_[t]        = gamma_inv_sigma_T_ * (u_[t] - u_nom_t);
      }

      const size_t k_ancillary =
          static_cast<size_t>((static_cast<Scalar>(1.0) - static_cast<Scalar>(param_.mppi.J)) * static_cast<Scalar>(K));
      const Scalar dt          = static_cast<Scalar>(param_.dt);
      const int8_t* map_data   = (map_ && map_w_ > 0 && map_h_ > 0) ? map_->data.data() : nullptr;
      const int n_threads      = std::max(1, param_.num_threads);

#pragma omp parallel num_threads(n_threads)
      {
        const size_t tid = static_cast<size_t>(omp_get_thread_num()) % thread_rngs_.size();
        auto local_rng   = thread_rngs_[tid];
        std::normal_distribution<Scalar> local_norm_dist(static_cast<Scalar>(0.0), static_cast<Scalar>(1.0));

#pragma omp for schedule(static)
        for (size_t k = 0; k < K; ++k) {
          Scalar total_cost    = static_cast<Scalar>(0.0);
          state_t x            = x_t;
          control_t* eps_row   = epsilon_flat_.data() + k * T;
          state_t* path_row    = sample_path_[k].data();
          const bool zero_ctrl = (k == 0);
          const bool pure_eps  = (!zero_ctrl && k < k_ancillary);

          for (size_t t = 0; t < T; ++t) {
            const control_t eps = sample_noise(local_rng, local_norm_dist);
            eps_row[t]          = eps;
            control_t v;
            if (zero_ctrl) {
              v.setZero();
            } else if (pure_eps) {
              v = eps;
            } else {
              v = u_[t] + eps;
            }
            x = f_(x, clamp(v), dt);
            total_cost += C(x, v, x_tar, map_data) + u_cost_coeff_[t].dot(v);
            path_row[t] = x;
          }
          cost_[k] = total_cost + phi(x, x_tar, map_data);
        }

        thread_rngs_[tid] = local_rng;
      }

      calc_weight(cost_);

      // キャッシュ効率の良い k 外側ループ + 極小重みサンプルのスキップ
      std::fill(w_epsilon_.begin(), w_epsilon_.end(), control_t::Zero());
      constexpr Scalar kWeightEps = static_cast<Scalar>(1e-12);
      for (size_t k = 0; k < K; ++k) {
        const Scalar wk = weight_[k];
        if (wk <= kWeightEps) continue;
        const control_t* eps_row = epsilon_flat_.data() + k * T;
        for (size_t t = 0; t < T; ++t) {
          w_epsilon_[t] += wk * eps_row[t];
        }
      }
      moving_average_inplace(w_epsilon_, static_cast<size_t>(param_.mppi.window_size));

      state_t x = x_t;
      for (size_t t = 0; t < T; ++t) {
        u_[t]        = clamp(u_[t] + w_epsilon_[t]);
        x            = f_(x, u_[t], dt);
        opt_path_[t] = x;
      }

      std::copy(u_.begin() + 1, u_.end(), u_pre_.begin());
      u_pre_.back() = u_.back();

      solve_time_ = static_cast<Scalar>(omp_get_wtime() - ts);
      spdlog::debug("MPPI solve time: {} [s]", solve_time_);
      return u_;
    }

    Scalar get_solve_time() const override { return solve_time_; }
    const std::vector<state_t>& get_opt_path() const override { return opt_path_; }
    const std::vector<std::vector<state_t>>& get_sample_path() const override { return sample_path_; }
    const std::vector<Scalar>& get_cost() const override { return cost_; }
  };

} // namespace mpc_navigation
