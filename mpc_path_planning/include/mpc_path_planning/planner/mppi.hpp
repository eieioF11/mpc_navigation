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
    using DynamicsFn = std::function<state_t(state_t, control_t, Scalar)>;

  private:
    std::shared_ptr<ext::GridMap> map_;
    DynamicsFn f_;
    const param_t<DIM_U, DIM_X> param_;
    std::vector<size_t> angle_index_;
    Scalar gamma_;
    Scalar inv_lambda_;
    Scalar eta_max_;
    bool lambda_auto_tuning_;
    Scalar solve_time_ = 0.0;

    Eigen::Matrix<Scalar, DIM_U, DIM_U> inv_sigma_;
    Eigen::Matrix<Scalar, DIM_U, DIM_U> sigma_chol_L_;
    std::array<Scalar, DIM_U> VEL_MAX;
    std::array<Scalar, DIM_U> VEL_MIN;
    std::vector<control_t> u_, u_pre_, u_nominal_;
    std::vector<state_t> opt_path_;
    std::vector<std::vector<state_t>> sample_path_;
    std::vector<std::vector<control_t>> epsilon_;
    std::vector<Scalar> weight_;
    std::vector<Scalar> cost_;

    std::mt19937_64 rng_;
    std::normal_distribution<Scalar> norm_dist_{static_cast<Scalar>(0.0), static_cast<Scalar>(1.0)};

    void angle_normalize(state_t& x) const {
      if (!param_.angle_normalization) return;
      for (const auto& index : angle_index_) {
        x(index) = common_utils::normalize_angle(x(index));
      }
    }

    control_t clamp(const control_t& v) const {
      control_t res;
      for (size_t i = 0; i < DIM_U; ++i) {
        res(static_cast<Eigen::Index>(i)) = std::clamp(v(static_cast<Eigen::Index>(i)), VEL_MIN[i], VEL_MAX[i]);
      }
      return res;
    }

    control_t noise() {
      control_t n;
      for (size_t i = 0; i < DIM_U; ++i) {
        n(static_cast<Eigen::Index>(i)) = norm_dist_(rng_);
      }
      return sigma_chol_L_ * n;
    }

    Scalar C(const state_t& x_s, const control_t& u_s, const state_t& x_tar) const {
      Scalar stage_cost = static_cast<Scalar>(0.0);
      state_t diff_x    = x_s - x_tar;
      angle_normalize(diff_x);
      stage_cost += diff_x.transpose() * param_.Q.template cast<Scalar>() * diff_x;
      stage_cost += u_s.transpose() * param_.R.template cast<Scalar>() * u_s;
      if (map_) {
        const Eigen::Vector2d gpos = map_->get_grid_pos(static_cast<double>(x_s(3)), static_cast<double>(x_s(4)));
        if (map_->is_contain(gpos)) {
          Scalar obs = static_cast<Scalar>(map_->at(gpos)) / static_cast<Scalar>(ext::GridMap::WALL_VALUE);
          if (obs <= static_cast<Scalar>(param_.min_cost_map_value)) {
            obs = static_cast<Scalar>(0.0);
          } else if (obs >= static_cast<Scalar>(param_.max_cost_map_value)) {
            obs = static_cast<Scalar>(1.0);
          }
          if (param_.use_cost_map) {
            stage_cost += static_cast<Scalar>(param_.obstacle_cost) * obs;
          } else if (map_->is_wall(gpos)) {
            stage_cost += static_cast<Scalar>(param_.obstacle_cost);
          }
        }
      }
      return stage_cost;
    }

    Scalar phi(const state_t& x_s, const state_t& x_tar) const {
      Scalar terminal_cost = static_cast<Scalar>(0.0);
      state_t diff_x       = x_s - x_tar;
      angle_normalize(diff_x);
      terminal_cost += diff_x.transpose() * param_.Q_T.template cast<Scalar>() * diff_x;
      if (map_) {
        const Eigen::Vector2d gpos = map_->get_grid_pos(static_cast<double>(x_s(3)), static_cast<double>(x_s(4)));
        if (map_->is_contain(gpos)) {
          Scalar obs = static_cast<Scalar>(map_->at(gpos)) / static_cast<Scalar>(ext::GridMap::WALL_VALUE);
          if (obs <= static_cast<Scalar>(param_.min_cost_map_value)) {
            obs = static_cast<Scalar>(0.0);
          } else if (obs >= static_cast<Scalar>(param_.max_cost_map_value)) {
            obs = static_cast<Scalar>(1.0);
          }
          if (param_.use_cost_map) {
            terminal_cost += static_cast<Scalar>(param_.obstacle_cost) * obs;
          } else if (map_->is_wall(gpos)) {
            terminal_cost += static_cast<Scalar>(param_.obstacle_cost);
          }
        }
      }
      return terminal_cost;
    }

    void calc_weight(const std::vector<Scalar>& s) {
      const Scalar rho = *std::min_element(s.begin(), s.end());
      Scalar eta       = static_cast<Scalar>(0.0);
      for (const auto& c : s) {
        eta += std::exp(-inv_lambda_ * (c - rho));
      }
      if (lambda_auto_tuning_) {
        Scalar lambda = static_cast<Scalar>(param_.mppi.lambda);
        if (eta > eta_max_) {
          eta_max_ = eta;
          lambda *= static_cast<Scalar>(0.9);
        } else if (eta < eta_max_) {
          lambda *= static_cast<Scalar>(1.2);
        }
        inv_lambda_ = static_cast<Scalar>(1.0) / lambda;
        eta         = static_cast<Scalar>(0.0);
        for (const auto& c : s) {
          eta += std::exp(-inv_lambda_ * (c - rho));
        }
      }
      const Scalar inv_eta = static_cast<Scalar>(1.0) / eta;
      for (size_t i = 0; i < param_.mppi.K; ++i) {
        weight_[i] = inv_eta * std::exp(-inv_lambda_ * (s[i] - rho));
      }
    }

    std::vector<control_t> moving_average(const std::vector<control_t>& xx, size_t window_size) const {
      const size_t n = xx.size();
      window_size    = std::max<size_t>(1, std::min(window_size, n));
      std::vector<control_t> xx_mean(n, control_t::Zero());
      const Scalar w_val = static_cast<Scalar>(1.0) / static_cast<Scalar>(window_size);

      for (size_t d = 0; d < DIM_U; ++d) {
        std::vector<Scalar> temp(n + window_size - 1, static_cast<Scalar>(0.0));
        const size_t pad = window_size / 2;
        for (size_t i = 0; i < n; ++i) {
          temp[i + pad] = xx[i](static_cast<Eigen::Index>(d));
        }
        for (size_t i = 0; i < n; ++i) {
          Scalar sum = static_cast<Scalar>(0.0);
          for (size_t j = 0; j < window_size; ++j) {
            sum += temp[i + j] * w_val;
          }
          xx_mean[i](static_cast<Eigen::Index>(d)) = sum;
        }
      }
      return xx_mean;
    }

  public:
    MPPIPathPlanner(const param_t<DIM_U, DIM_X>& param, DynamicsFn f)
        : f_(std::move(f)), param_(param), lambda_auto_tuning_(param.mppi.lambda_auto_tuning), rng_(std::random_device{}()) {
      gamma_ = static_cast<Scalar>(param_.mppi.lambda) * (static_cast<Scalar>(1.0) - static_cast<Scalar>(param_.mppi.alpha));

      epsilon_.resize(param_.mppi.K, std::vector<control_t>(param_.T, control_t::Zero()));
      sample_path_.resize(param_.mppi.K, std::vector<state_t>(param_.T, state_t::Zero()));
      cost_.assign(param_.mppi.K, static_cast<Scalar>(0.0));
      weight_.assign(param_.mppi.K, static_cast<Scalar>(0.0));

      u_.assign(param_.T, control_t::Zero());
      u_pre_     = u_;
      u_nominal_ = u_;
      opt_path_.assign(param_.T, state_t::Zero());

      VEL_MIN.fill(static_cast<Scalar>(-1.0));
      VEL_MAX.fill(static_cast<Scalar>(1.0));

      const auto sigma_mat = param_.mppi.sigma.template cast<Scalar>();
      inv_sigma_           = sigma_mat.inverse();
      Eigen::LLT<Eigen::Matrix<Scalar, DIM_U, DIM_U>> llt(sigma_mat);
      sigma_chol_L_ = llt.matrixL();

      inv_lambda_ = static_cast<Scalar>(1.0) / static_cast<Scalar>(param_.mppi.lambda);
      eta_max_    = static_cast<Scalar>(0.0);

      if (param_.angle_normalization) {
        const std::array<std::string, 3> keys = {"roll", "pitch", "yaw"};
        for (const auto& k : keys) {
          const size_t idx = param_.index(k);
          if (idx != static_cast<size_t>(-1)) {
            angle_index_.push_back(idx);
          }
        }
      }
    }

    std::string name() const override { return "mppi"; }

    void set_u_limit(std::array<Scalar, DIM_U> min, std::array<Scalar, DIM_U> max) override {
      VEL_MIN = min;
      VEL_MAX = max;
    }

    void set_map(const ext::GridMap& map) override { map_ = std::make_shared<ext::GridMap>(map); }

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
      angle_normalize(x_t);
      u_ = u_pre_;

      const size_t x_idx   = param_.index("x");
      const size_t y_idx   = param_.index("y");
      const size_t yaw_idx = param_.index("yaw");
      if (!param_.holonomic && x_idx < DIM_X && y_idx < DIM_X && yaw_idx < DIM_X) {
        const Scalar dx = x_tar(static_cast<Eigen::Index>(x_idx)) - x_t(static_cast<Eigen::Index>(x_idx));
        const Scalar dy = x_tar(static_cast<Eigen::Index>(y_idx)) - x_t(static_cast<Eigen::Index>(y_idx));
        if (std::hypot(dx, dy) >= static_cast<Scalar>(param_.terminal_distance)) {
          x_tar(static_cast<Eigen::Index>(yaw_idx)) = std::atan2(dy, dx);
        }
      }

#pragma omp parallel for schedule(dynamic) num_threads(param_.num_threads)
      for (size_t k = 0; k < param_.mppi.K; ++k) {
        cost_[k]  = static_cast<Scalar>(0.0);
        state_t x = x_t;
        for (size_t t = 0; t < param_.T; ++t) {
          epsilon_[k][t] = noise();
          control_t v    = u_[t] + epsilon_[k][t];
          if (k == 0) {
            v.setZero();
          } else if (k < static_cast<size_t>((static_cast<Scalar>(1.0) - static_cast<Scalar>(param_.mppi.J)) * static_cast<Scalar>(param_.mppi.K))) {
            v = epsilon_[k][t];
          }
          x                       = f_(x, clamp(v), static_cast<Scalar>(param_.dt));
          const control_t u_nom_k = (t < u_nominal_.size()) ? u_nominal_[t] : control_t::Zero();
          cost_[k] += C(x, v, x_tar) + gamma_ * ((u_[t] - u_nom_k).transpose() * inv_sigma_ * v)(0, 0);
          sample_path_[k][t] = x;
        }
        cost_[k] += phi(x, x_tar);
      }

      calc_weight(cost_);

      std::vector<control_t> w_epsilon(param_.T, control_t::Zero());
      for (size_t t = 0; t < param_.T; ++t) {
        for (size_t k = 0; k < param_.mppi.K; ++k) {
          w_epsilon[t] += weight_[k] * epsilon_[k][t];
        }
      }
      w_epsilon = moving_average(w_epsilon, static_cast<size_t>(param_.mppi.window_size));

      state_t x = x_t;
      for (size_t t = 0; t < param_.T; ++t) {
        u_[t]        = clamp(u_[t] + w_epsilon[t]);
        x            = f_(x, u_[t], static_cast<Scalar>(param_.dt));
        opt_path_[t] = x;
      }

      if (!u_.empty()) {
        std::copy(u_.begin() + 1, u_.end(), u_pre_.begin());
        u_pre_.back() = u_.back();
      }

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