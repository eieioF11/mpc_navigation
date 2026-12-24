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
    size_t x_idx_      = 3;
    size_t y_idx_      = 4;
    size_t yaw_idx_    = 5;
    Scalar wheelbase_  = static_cast<Scalar>(0.54);
    bool is_ackermann_ = false;
    bool is_holonomic_ = false;

    Scalar gamma_;
    Scalar lambda_;
    Scalar inv_lambda_;
    Scalar eta_max_;
    bool lambda_auto_tuning_;
    Scalar solve_time_    = static_cast<Scalar>(0.0);
    Scalar obstacle_cost_ = static_cast<Scalar>(2000.0);
    std::array<Scalar, 101> obs_cost_lut_{};

    // GridMap + ESDF 高速参照用キャッシュ
    double map_inv_res_   = 20.0;
    double map_origin_x_  = 0.0;
    double map_origin_y_  = 0.0;
    double map_origin_ix_ = 0.0;
    double map_origin_iy_ = 0.0;
    int map_w_            = 0;
    int map_h_            = 0;
    bool has_obstacles_   = false;
    Scalar d_safe_        = static_cast<Scalar>(0.45);
    std::vector<float> sdf_;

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

    inline bool sample_sdf(double x, double y, Scalar& sdf_out) const {
      if (!has_obstacles_ || map_w_ < 2 || map_h_ < 2 || sdf_.empty()) return false;
      const double fx = (x - map_origin_x_) * map_inv_res_ - 0.5;
      const double fy = (y - map_origin_y_) * map_inv_res_ - 0.5;
      if (fx < 0.0 || fy < 0.0 || fx >= static_cast<double>(map_w_ - 1) || fy >= static_cast<double>(map_h_ - 1)) return false;
      const int x0     = static_cast<int>(std::floor(fx));
      const int y0     = static_cast<int>(std::floor(fy));
      const double tx  = fx - static_cast<double>(x0);
      const double ty  = fy - static_cast<double>(y0);
      const size_t r0  = static_cast<size_t>(y0) * static_cast<size_t>(map_w_);
      const size_t r1  = r0 + static_cast<size_t>(map_w_);
      const double s00 = static_cast<double>(sdf_[r0 + static_cast<size_t>(x0)]);
      const double s10 = static_cast<double>(sdf_[r0 + static_cast<size_t>(x0 + 1)]);
      const double s01 = static_cast<double>(sdf_[r1 + static_cast<size_t>(x0)]);
      const double s11 = static_cast<double>(sdf_[r1 + static_cast<size_t>(x0 + 1)]);
      const double s0  = s00 + tx * (s10 - s00);
      const double s1  = s01 + tx * (s11 - s01);
      sdf_out          = static_cast<Scalar>(s0 + ty * (s1 - s0));
      return true;
    }

    inline Scalar eval_point_obstacle_cost(double px, double py, const int8_t* map_data) const {
      Scalar cost = static_cast<Scalar>(0.0);
      Scalar sd   = static_cast<Scalar>(0.0);
      if (sample_sdf(px, py, sd) && sd < d_safe_) {
        const Scalar inv_ds = static_cast<Scalar>(1.0) / d_safe_;
        const Scalar phi    = (d_safe_ - sd) * inv_ds;
        cost += obstacle_cost_ * phi * phi;
        if (sd <= static_cast<Scalar>(0.0)) {
          const Scalar pen = static_cast<Scalar>(1.5) - sd * inv_ds;
          cost += static_cast<Scalar>(4.0) * obstacle_cost_ * pen * pen;
        }
      }

      const int gx = static_cast<int>(std::floor((px - map_origin_x_) * map_inv_res_));
      const int gy = static_cast<int>(std::floor((py - map_origin_y_) * map_inv_res_));
      if (gx >= 0 && gx < map_w_ && gy >= 0 && gy < map_h_) {
        const int8_t raw = map_data[static_cast<size_t>(gy) * static_cast<size_t>(map_w_) + static_cast<size_t>(gx)];
        if (raw > 0) {
          cost += static_cast<Scalar>(0.25) * obs_cost_lut_[static_cast<size_t>(raw <= 100 ? raw : 100)];
        }
      }
      return cost;
    }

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

    inline Scalar C(const state_t& x_s, const control_t& u_s, const state_t& x_tar, const int8_t* map_data, const state_t& q_diag_eff,
                    const StateMat& q_mat_eff) const {
      state_t diff_x = x_s - x_tar;
      angle_normalize(diff_x);
      Scalar stage_cost = is_Q_diag_ ? (diff_x.array().square() * q_diag_eff.array()).sum() : (diff_x.transpose() * q_mat_eff * diff_x)(0, 0);
      stage_cost += is_R_diag_ ? (u_s.array().square() * R_diag_.array()).sum() : (u_s.transpose() * R_mat_ * u_s)(0, 0);
      stage_cost += map_obstacle_cost(x_s, map_data);
      return stage_cost;
    }

    inline Scalar phi(const state_t& x_s, const state_t& x_tar, const int8_t* map_data, const state_t& qt_diag_eff,
                      const StateMat& qt_mat_eff) const {
      state_t diff_x = x_s - x_tar;
      angle_normalize(diff_x);
      Scalar terminal_cost =
          is_QT_diag_ ? (diff_x.array().square() * qt_diag_eff.array()).sum() : (diff_x.transpose() * qt_mat_eff * diff_x)(0, 0);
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
        if (eta > eta_max_) {
          eta_max_ = eta;
          lambda_  = std::max(static_cast<Scalar>(0.5), lambda_ * static_cast<Scalar>(0.9));
        } else if (eta < static_cast<Scalar>(0.05) * static_cast<Scalar>(K)) {
          lambda_ = std::min(static_cast<Scalar>(5000.0), lambda_ * static_cast<Scalar>(1.2));
        }
        const Scalar next_inv_lambda = static_cast<Scalar>(1.0) / lambda_;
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

    // 累積和を用いた O(T) 移動平均（端部での振幅減衰を防止＋過度な平滑化を制限）
    void moving_average_inplace(std::vector<control_t>& xx, size_t window_size) {
      const size_t n = xx.size();
      if (n == 0) return;
      const size_t max_win = std::max<size_t>(1, n / 4);
      window_size          = std::max<size_t>(1, std::min(window_size, max_win));
      if (window_size <= 1) return;
      const size_t pad = window_size / 2;

      ma_prefix_[0].setZero();
      for (size_t i = 0; i < n; ++i) {
        ma_prefix_[i + 1] = ma_prefix_[i] + xx[i];
      }
      for (size_t i = 0; i < n; ++i) {
        const size_t lo = (i > pad) ? (i - pad) : 0;
        const size_t hi = std::min(n, i + window_size - pad);
        const Scalar inv_cnt = static_cast<Scalar>(1.0) / static_cast<Scalar>(std::max<size_t>(1, hi - lo));
        xx[i]                = (ma_prefix_[hi] - ma_prefix_[lo]) * inv_cnt;
      }
    }

  public:
    MPPIPathPlanner(const param_t<DIM_U, DIM_X>& param, DynamicsFn f)
        : f_(std::move(f)), param_(param), lambda_auto_tuning_(param.mppi.lambda_auto_tuning) {
      lambda_        = static_cast<Scalar>(std::max(0.1, param_.mppi.lambda));
      gamma_         = lambda_ * (static_cast<Scalar>(1.0) - static_cast<Scalar>(param_.mppi.alpha));
      obstacle_cost_ = static_cast<Scalar>(param_.obstacle_cost);
      wheelbase_     = static_cast<Scalar>(std::max(0.05, param_.wheelbase));
      is_ackermann_  = (param_.motion_model == MotionModelType::Ackermann);
      is_holonomic_  = param_.holonomic || (param_.motion_model == MotionModelType::Holonomic);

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

      inv_lambda_ = static_cast<Scalar>(1.0) / lambda_;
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
      map_           = std::make_shared<ext::GridMap>(map);
      has_obstacles_ = false;
      sdf_.clear();
      if (map_->info.resolution > 1e-9 && map_->info.width > 0 && map_->info.height > 0 &&
          map_->data.size() >= static_cast<size_t>(map_->info.width) * static_cast<size_t>(map_->info.height)) {
        const double res = map_->info.resolution;
        map_inv_res_     = 1.0 / res;
        map_origin_x_    = map_->info.origin.x();
        map_origin_y_    = map_->info.origin.y();
        map_origin_ix_   = std::round(-map_origin_x_ * map_inv_res_);
        map_origin_iy_   = std::round(-map_origin_y_ * map_inv_res_);
        map_w_           = static_cast<int>(map_->info.width);
        map_h_           = static_cast<int>(map_->info.height);
        d_safe_          = static_cast<Scalar>(std::clamp(std::max(0.45, 3.0 * res), 0.35, 0.75));
        build_signed_distance_field();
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
      lambda_     = static_cast<Scalar>(std::max(0.1, param_.mppi.lambda));
      inv_lambda_ = static_cast<Scalar>(1.0) / lambda_;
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

      StateMat q_mat_eff   = Q_mat_;
      StateMat qt_mat_eff  = QT_mat_;
      state_t q_diag_eff   = Q_diag_;
      state_t qt_diag_eff  = QT_diag_;
      if (!is_holonomic_ && x_idx_ < DIM_X && y_idx_ < DIM_X && yaw_idx_ < DIM_X) {
        const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
        const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
        const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
        const Scalar dx         = x_tar(ix) - x_t(ix);
        const Scalar dy         = x_tar(iy) - x_t(iy);
        const Scalar dist_g     = std::hypot(dx, dy);
        if (is_ackermann_) {
          const Scalar tan_max    = std::max(static_cast<Scalar>(0.05), std::tan(static_cast<Scalar>(std::clamp(param_.max_steer_angle, 0.05, 1.35))));
          const Scalar align_dist = std::max(static_cast<Scalar>(1.2), static_cast<Scalar>(1.8) * (wheelbase_ / tan_max));
          if (dist_g >= align_dist) {
            x_tar(iyaw) = std::atan2(dy, dx);
          } else {
            // ゴール近傍で位置が十分近いのに姿勢ズレが残っている場合は、姿勢重みを強化し切り返しを許容する
            const Scalar yaw_err = std::abs(common_utils::normalize_angle(x_tar(iyaw) - x_t(iyaw)));
            if (dist_g < static_cast<Scalar>(0.55) && yaw_err > static_cast<Scalar>(0.15)) {
              q_mat_eff(ix, ix) *= static_cast<Scalar>(0.35);
              q_mat_eff(iy, iy) *= static_cast<Scalar>(0.35);
              q_diag_eff(ix) *= static_cast<Scalar>(0.35);
              q_diag_eff(iy) *= static_cast<Scalar>(0.35);
              q_mat_eff(iyaw, iyaw) *= static_cast<Scalar>(3.0);
              qt_mat_eff(iyaw, iyaw) *= static_cast<Scalar>(4.0);
              q_diag_eff(iyaw) *= static_cast<Scalar>(3.0);
              qt_diag_eff(iyaw) *= static_cast<Scalar>(4.0);
            }
          }
        } else if (dist_g >= static_cast<Scalar>(param_.terminal_distance)) {
          x_tar(iyaw) = std::atan2(dy, dx);
        }
        // 障害物接近・遮蔽時は直線方向への yaw コストを緩和
        if (has_obstacles_) {
          const Scalar check_len = std::min(dist_g, static_cast<Scalar>(T * param_.dt) * std::max(std::abs(VEL_MAX[0]), static_cast<Scalar>(0.3)));
          const int n_chk        = std::max(2, static_cast<int>(std::ceil(check_len * map_inv_res_)));
          bool blocking          = false;
          for (int s = 0; s <= n_chk; ++s) {
            const Scalar frac = (dist_g > static_cast<Scalar>(1e-4))
                                    ? (check_len * static_cast<Scalar>(s) / (static_cast<Scalar>(n_chk) * dist_g))
                                    : static_cast<Scalar>(0.0);
            Scalar sd         = static_cast<Scalar>(0.0);
            if (sample_sdf(static_cast<double>(x_t(ix) + dx * frac), static_cast<double>(x_t(iy) + dy * frac), sd) && sd < d_safe_) {
              blocking = true;
              break;
            }
          }
          if (blocking) {
            q_mat_eff(iyaw, iyaw) *= static_cast<Scalar>(0.1);
            qt_mat_eff(iyaw, iyaw) *= static_cast<Scalar>(0.1);
            q_diag_eff(iyaw) *= static_cast<Scalar>(0.1);
            qt_diag_eff(iyaw) *= static_cast<Scalar>(0.1);
          }
        }
      }

      // k に依存しない gamma * inv_sigma^T * (u_[t] - u_nominal_[t]) を事前計算
      for (size_t t = 0; t < T; ++t) {
        const control_t u_nom_t = (t < u_nominal_.size()) ? u_nominal_[t] : control_t::Zero();
        u_cost_coeff_[t]        = gamma_inv_sigma_T_ * (u_[t] - u_nom_t);
      }

      const size_t k_explore = std::min(K, std::max<size_t>(3, static_cast<size_t>(std::clamp(param_.mppi.J, 0.05, 0.5) * static_cast<double>(K))));
      const Scalar dt        = static_cast<Scalar>(param_.dt);
      const int8_t* map_data = (map_ && map_w_ > 0 && map_h_ > 0) ? map_->data.data() : nullptr;
      const int n_threads    = std::max(1, param_.num_threads);

      // 時間相関（AR(1) 色付き）ノイズ係数：滑らかな回避曲線サンプルを効率的に生成
      constexpr Scalar kNoiseRho   = static_cast<Scalar>(0.85);
      const Scalar kNoiseScale     = std::sqrt(static_cast<Scalar>(1.0) - kNoiseRho * kNoiseRho);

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
          const bool zero_ctrl   = (k == 0);
          const bool det_left    = (k == 1 && !is_holonomic_);
          const bool det_right   = (k == 2 && !is_holonomic_);
          const bool det_rev_l   = (k == 3 && is_ackermann_ && VEL_MIN[0] < static_cast<Scalar>(-1e-3));
          const bool det_rev_r   = (k == 4 && is_ackermann_ && VEL_MIN[0] < static_cast<Scalar>(-1e-3));
          const bool det_short_l = (k == 5 && is_ackermann_ && VEL_MIN[0] < static_cast<Scalar>(-1e-3));
          const bool det_short_r = (k == 6 && is_ackermann_ && VEL_MIN[0] < static_cast<Scalar>(-1e-3));
          const bool pure_eps    = (!zero_ctrl && !det_left && !det_right && !det_rev_l && !det_rev_r && !det_short_l && !det_short_r && k < k_explore);
          control_t eps_corr     = control_t::Zero();

          for (size_t t = 0; t < T; ++t) {
            const control_t eps_raw = sample_noise(local_rng, local_norm_dist);
            eps_corr                = (t == 0) ? eps_raw : control_t(kNoiseRho * eps_corr + kNoiseScale * eps_raw);
            control_t v;
            if (zero_ctrl) {
              v.setZero();
            } else if (det_left || det_right) {
              v.setZero();
              if constexpr (DIM_U >= 3) {
                v(0) = static_cast<Scalar>(0.65) * VEL_MAX[0];
                v(2) = (t < T / 2) ? (det_left ? static_cast<Scalar>(0.85) * VEL_MAX[2] : static_cast<Scalar>(0.85) * VEL_MIN[2])
                                   : static_cast<Scalar>(0.0);
              }
            } else if (det_rev_l || det_rev_r) {
              // アッカーマン向け切り返し探索サンプル（前半ステア後退 → 後半逆ステア前進）
              v.setZero();
              if constexpr (DIM_U >= 3) {
                if (t < T / 2) {
                  v(0) = static_cast<Scalar>(0.65) * VEL_MIN[0];
                  v(2) = det_rev_l ? static_cast<Scalar>(0.85) * VEL_MAX[2] : static_cast<Scalar>(0.85) * VEL_MIN[2];
                } else {
                  v(0) = static_cast<Scalar>(0.65) * VEL_MAX[0];
                  v(2) = det_rev_l ? static_cast<Scalar>(0.85) * VEL_MIN[2] : static_cast<Scalar>(0.85) * VEL_MAX[2];
                }
              }
            } else if (det_short_l || det_short_r) {
              // ゴール近傍での小角度補正向け短距離切り返しサンプル（T/3 後退 → T/3 逆ステア前進 → 停止）
              v.setZero();
              if constexpr (DIM_U >= 3) {
                const size_t seg = std::max<size_t>(3, T / 3);
                if (t < seg) {
                  v(0) = static_cast<Scalar>(0.75) * VEL_MIN[0];
                  v(2) = det_short_l ? static_cast<Scalar>(0.90) * VEL_MAX[2] : static_cast<Scalar>(0.90) * VEL_MIN[2];
                } else if (t < 2 * seg) {
                  v(0) = static_cast<Scalar>(0.60) * VEL_MAX[0];
                  v(2) = det_short_l ? static_cast<Scalar>(0.90) * VEL_MIN[2] : static_cast<Scalar>(0.90) * VEL_MAX[2];
                }
              }
            } else if (pure_eps) {
              v = eps_corr;
            } else {
              v = u_[t] + eps_corr;
            }
            const control_t v_clamped = clamp(v);
            // 実際に適用された摂動 (v_clamped - u_[t]) を保持することで zero/pure_eps でも正確な重み付き更新を行う
            eps_row[t] = v_clamped - u_[t];
            x          = f_(x, v_clamped, dt);
            total_cost += C(x, v_clamped, x_tar, map_data, q_diag_eff, q_mat_eff) + u_cost_coeff_[t].dot(v_clamped);
            path_row[t] = x;
          }
          cost_[k] = total_cost + phi(x, x_tar, map_data, qt_diag_eff, qt_mat_eff);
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

      // 加重平均軌道をロールアウトし、左右対称障害物による双峰平均（中央突入）を検出したら最良ホモトピー側へ切替
      state_t x           = x_t;
      Scalar avg_min_sdf  = static_cast<Scalar>(1e9);
      Scalar avg_cost     = static_cast<Scalar>(0.0);
      std::vector<control_t> u_avg(T);
      for (size_t t = 0; t < T; ++t) {
        u_avg[t]     = clamp(u_[t] + w_epsilon_[t]);
        x            = f_(x, u_avg[t], dt);
        opt_path_[t] = x;
        avg_cost += C(x, u_avg[t], x_tar, map_data, q_diag_eff, q_mat_eff);
        if (has_obstacles_ && x_idx_ < DIM_X && y_idx_ < DIM_X) {
          Scalar sd = static_cast<Scalar>(0.0);
          if (sample_sdf(static_cast<double>(x(static_cast<Eigen::Index>(x_idx_))),
                         static_cast<double>(x(static_cast<Eigen::Index>(y_idx_))), sd)) {
            avg_min_sdf = std::min(avg_min_sdf, sd);
          }
          if (is_ackermann_ && yaw_idx_ < DIM_X) {
            const double yaw = static_cast<double>(x(static_cast<Eigen::Index>(yaw_idx_)));
            if (sample_sdf(static_cast<double>(x(static_cast<Eigen::Index>(x_idx_))) + static_cast<double>(wheelbase_) * std::cos(yaw),
                           static_cast<double>(x(static_cast<Eigen::Index>(y_idx_))) + static_cast<double>(wheelbase_) * std::sin(yaw), sd)) {
              avg_min_sdf = std::min(avg_min_sdf, sd);
            }
          }
        }
      }
      avg_cost += phi(x, x_tar, map_data, qt_diag_eff, qt_mat_eff);

      const size_t k_best = static_cast<size_t>(std::distance(cost_.begin(), std::min_element(cost_.begin(), cost_.end())));
      if (has_obstacles_ && avg_min_sdf < static_cast<Scalar>(0.15) && cost_[k_best] < avg_cost) {
        // 最良サンプル k_best と同じ旋回方向のサンプルのみで再加重平均（左右相殺を完全に防止）
        Scalar best_w_sum = static_cast<Scalar>(0.0);
        if constexpr (DIM_U >= 3) {
          const control_t* best_eps = epsilon_flat_.data() + k_best * T;
          for (size_t t = 0; t < std::min<size_t>(T / 2 + 1, T); ++t) {
            const Scalar w_term = is_ackermann_ ? ((u_[t](0) + best_eps[t](0)) * (u_[t](2) + best_eps[t](2))) : (u_[t](2) + best_eps[t](2));
            best_w_sum += w_term;
          }
        }
        std::fill(w_epsilon_.begin(), w_epsilon_.end(), control_t::Zero());
        Scalar w_branch_sum = static_cast<Scalar>(0.0);
        for (size_t k = 0; k < K; ++k) {
          const Scalar wk = weight_[k];
          if (wk <= kWeightEps) continue;
          const control_t* eps_row = epsilon_flat_.data() + k * T;
          if constexpr (DIM_U >= 3) {
            Scalar k_w_sum = static_cast<Scalar>(0.0);
            for (size_t t = 0; t < std::min<size_t>(T / 2 + 1, T); ++t) {
              const Scalar w_term = is_ackermann_ ? ((u_[t](0) + eps_row[t](0)) * (u_[t](2) + eps_row[t](2))) : (u_[t](2) + eps_row[t](2));
              k_w_sum += w_term;
            }
            if (k != k_best && best_w_sum * k_w_sum < static_cast<Scalar>(0.0)) continue;
          }
          w_branch_sum += wk;
          for (size_t t = 0; t < T; ++t) {
            w_epsilon_[t] += wk * eps_row[t];
          }
        }
        if (w_branch_sum > kWeightEps) {
          const Scalar inv_bs = static_cast<Scalar>(1.0) / w_branch_sum;
          for (size_t t = 0; t < T; ++t) w_epsilon_[t] *= inv_bs;
          moving_average_inplace(w_epsilon_, static_cast<size_t>(param_.mppi.window_size));
        } else {
          const control_t* best_eps = epsilon_flat_.data() + k_best * T;
          for (size_t t = 0; t < T; ++t) w_epsilon_[t] = best_eps[t];
        }
        x = x_t;
        for (size_t t = 0; t < T; ++t) {
          u_[t]        = clamp(u_[t] + w_epsilon_[t]);
          x            = f_(x, u_[t], dt);
          opt_path_[t] = x;
        }
      } else {
        u_.swap(u_avg);
      }

      // 最終安全ブレーキ：最適経路の直近ステップが障害物へ突入している場合の緊急回避・停止
      if (has_obstacles_ && !is_holonomic_ && x_idx_ < DIM_X && y_idx_ < DIM_X && yaw_idx_ < DIM_X) {
        if constexpr (DIM_U >= 3) {
          const Eigen::Index ix   = static_cast<Eigen::Index>(x_idx_);
          const Eigen::Index iy   = static_cast<Eigen::Index>(y_idx_);
          const Eigen::Index iyaw = static_cast<Eigen::Index>(yaw_idx_);
          const size_t n_imm      = std::min<size_t>(3, T);
          Scalar min_imm_sdf      = static_cast<Scalar>(1e9);
          for (size_t t = 0; t < n_imm; ++t) {
            Scalar sd = static_cast<Scalar>(0.0);
            if (sample_sdf(static_cast<double>(opt_path_[t](ix)), static_cast<double>(opt_path_[t](iy)), sd)) {
              min_imm_sdf = std::min(min_imm_sdf, sd);
            }
            if (is_ackermann_) {
              const Scalar cy = std::cos(opt_path_[t](iyaw));
              const Scalar sy = std::sin(opt_path_[t](iyaw));
              if (sample_sdf(static_cast<double>(opt_path_[t](ix) + wheelbase_ * cy),
                             static_cast<double>(opt_path_[t](iy) + wheelbase_ * sy), sd)) {
                min_imm_sdf = std::min(min_imm_sdf, sd);
              }
            }
          }
          if (min_imm_sdf < static_cast<Scalar>(0.05)) {
            const Scalar yaw     = x_t(iyaw);
            const Scalar r_probe = std::max(static_cast<Scalar>(0.35), d_safe_);
            Scalar sd_l = static_cast<Scalar>(0.0), sd_r = static_cast<Scalar>(0.0);
            const bool ok_l = sample_sdf(static_cast<double>(x_t(ix) + r_probe * std::cos(yaw + static_cast<Scalar>(0.8))),
                                         static_cast<double>(x_t(iy) + r_probe * std::sin(yaw + static_cast<Scalar>(0.8))), sd_l);
            const bool ok_r = sample_sdf(static_cast<double>(x_t(ix) + r_probe * std::cos(yaw - static_cast<Scalar>(0.8))),
                                         static_cast<double>(x_t(iy) + r_probe * std::sin(yaw - static_cast<Scalar>(0.8))), sd_r);
            if (is_ackermann_) {
              Scalar sd_b         = static_cast<Scalar>(0.0);
              const bool ok_b     = sample_sdf(static_cast<double>(x_t(ix) - r_probe * std::cos(yaw)),
                                               static_cast<double>(x_t(iy) - r_probe * std::sin(yaw)), sd_b);
              const bool can_back = (VEL_MIN[0] < static_cast<Scalar>(-1e-3)) && ok_b && (sd_b > static_cast<Scalar>(0.12));
              const Scalar escape_steer = (ok_l && ok_r && sd_r > sd_l) ? (static_cast<Scalar>(0.75) * VEL_MAX[2])
                                                                        : (static_cast<Scalar>(0.75) * VEL_MIN[2]);
              for (size_t t = 0; t < std::min<size_t>(5, T); ++t) {
                if (u_[t](0) > static_cast<Scalar>(0.0)) {
                  if (can_back) {
                    u_[t](0) = std::clamp(static_cast<Scalar>(0.5) * VEL_MIN[0], VEL_MIN[0], static_cast<Scalar>(0.0));
                    u_[t](2) = std::clamp(escape_steer, VEL_MIN[2], VEL_MAX[2]);
                  } else {
                    u_[t](0) = static_cast<Scalar>(0.0);
                  }
                }
              }
            } else {
              const Scalar turn_w = (ok_l && ok_r && sd_r > sd_l) ? (static_cast<Scalar>(0.7) * VEL_MIN[2]) : (static_cast<Scalar>(0.7) * VEL_MAX[2]);
              for (size_t t = 0; t < std::min<size_t>(5, T); ++t) {
                if (u_[t](0) > static_cast<Scalar>(0.0)) u_[t](0) = static_cast<Scalar>(0.0);
                u_[t](2) = std::clamp(turn_w, VEL_MIN[2], VEL_MAX[2]);
              }
            }
          }
        }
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
