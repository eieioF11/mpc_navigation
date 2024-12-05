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
#include <random>
#include <stdio.h>
#include <unistd.h>
#include <vector>
// OpenMP
#include <omp.h>
// Eigen
#include <Eigen/Dense>
//
#include "common_utils/common_utils.hpp"
#include "param.hpp"

namespace MPPI {
  constexpr int DIM_U = 3;
  constexpr int DIM_X = 6;
  typedef Eigen::Matrix<double, DIM_U, 1> vec3_t;
  typedef Eigen::Matrix<double, DIM_X, 1> vec6_t;

  class MPPIPathPlanner {
  private:
    typedef vec3_t control_t;
    typedef vec6_t state_t;

    // log
    common_utils::Logger logger;

    std::shared_ptr<ext::GridMap> map_;

    std::function<state_t(state_t, control_t, double)> f_;
    state_t x_t;
    param_t param_;
    double ganmma_;
    double inv_lambda_;
    double eta_max_;

    bool lambda_auto_tuning_;

    double solve_time_;

    Eigen::Matrix<double, 3, 3> inv_sigma_;
    std::array<double, 3> VEL_MAX = {1.0, 1.0, 1.0};
    std::array<double, 3> VEL_MIN = {-1.0, -1.0, -1.0};
    std::vector<control_t> u_, u_pre_, u_nominal_;
    std::vector<state_t> opt_path_;
    std::vector<std::vector<state_t>> sample_path_;
    std::vector<std::vector<vec3_t>> epsilon_;

    std::vector<double> weight_;
    std::vector<double> cost_;

    control_t clamp(const control_t& v) {
      control_t res;
      for (int i = 0; i < DIM_U; ++i)
        res(i) = std::clamp(v(i), VEL_MIN[i], VEL_MAX[i]);
      return res;
    }
    // ノイズ計算
    control_t noise() {
      // std::mt19937 engine((std::random_device())());
      std::mt19937_64 engine((std::random_device())());
      std::normal_distribution<> dist(0.0, 1.0);
      Eigen::LLT<Eigen::MatrixXd> llt(param_.sigma);
      Eigen::MatrixXd L = llt.matrixL();
      vec3_t n;
      for (size_t i = 0; i < DIM_U; ++i)
        n(i) = dist(engine);
      return L * n;
    }
    // 　コスト関数
    double C(const state_t& x_t, const control_t& u_t, const state_t& x_tar) {
      double stage_cost = 0.0;
      state_t diff_x    = x_t - x_tar;
      diff_x(5)         = common_utils::normalize_angle(diff_x(5));
      stage_cost += diff_x.transpose() * param_.Q * diff_x;
      stage_cost += u_t.transpose() * param_.R * u_t;
      if (map_) {
        Eigen::Vector2d gpos = map_->get_grid_pos(x_t(3), x_t(4));
        if (map_->is_contain(gpos)) {
          double cost = static_cast<double>(map_->at(gpos)) / static_cast<double>(ext::GridMap::WALL_VALUE);
          if (cost <= param_.min_cost_map_value)
            cost = 0.0;
          else if (cost >= param_.max_cost_map_value)
            cost = 1.0;
          if (param_.use_cost_map)
            stage_cost += param_.obstacle_cost * cost;
          else if (map_->is_wall(gpos))
            stage_cost += param_.obstacle_cost;
        }
      }
      return stage_cost;
    }
    double phi(const state_t& x_t, const state_t& x_tar) {
      double terminal_cost = 0.0;
      state_t diff_x       = x_t - x_tar;
      diff_x(5)            = common_utils::normalize_angle(diff_x(5));
      terminal_cost += diff_x.transpose() * param_.Q_T * diff_x;
      if (map_) {
        Eigen::Vector2d gpos = map_->get_grid_pos(x_t(3), x_t(4));
        if (map_->is_contain(gpos)) {
          double cost = static_cast<double>(map_->at(gpos)) / static_cast<double>(ext::GridMap::WALL_VALUE);
          if (cost <= param_.min_cost_map_value)
            cost = 0.0;
          else if (cost >= param_.max_cost_map_value)
            cost = 1.0;
          if (param_.use_cost_map)
            terminal_cost += param_.obstacle_cost * cost;
          else if (map_->is_wall(gpos))
            terminal_cost += param_.obstacle_cost;
        }
      }
      return terminal_cost;
    }
    // 重み計算
    void calc_weight(const std::vector<double>& s) {
      auto min_element = std::min_element(s.begin(), s.end());
      double rho       = *min_element;
      // 正規化項計算
      double eta = 0;
      // #pragma omp parallel for reduction(+ : eta) schedule(dynamic)
      for (const auto& c : s)
        eta += std::exp(-inv_lambda_ * (c - rho));
      // 温度パラメータ自動調整
      if (lambda_auto_tuning_) {
        double lambda = param_.lambda;
        if (eta > eta_max_) eta_max_ = eta; // 最大値更新
        if (eta > eta_max_)
          lambda *= 0.9;
        else if (eta < eta_max_)
          lambda *= 1.2;
        inv_lambda_ = 1.0 / lambda;
        std::cout << logger.DEBUG() << "eta:" << eta << ",eta_max:" << eta_max_ << common_utils::Logger::endl;
        std::cout << logger.DEBUG() << "auto tuning lambda:" << lambda << common_utils::Logger::endl;
        eta = 0;
        for (const auto& c : s)
          eta += std::exp(-inv_lambda_ * (c - rho));
      }
      double inv_eta = 1.0 / eta;
      // 重み計算
      // #pragma omp parallel for schedule(dynamic)
      for (size_t i = 0; i < param_.K; ++i)
        weight_[i] = inv_eta * std::exp(-inv_lambda_ * (s[i] - rho));
    }

    std::vector<control_t> moveing_average(const std::vector<control_t>& xx, const size_t& window_size) {
      const size_t n = xx.size();
      std::vector<control_t> xx_mean(n, vec3_t::Zero(DIM_U, 1));
      std::vector<double> window(window_size, 1.0 / window_size);
#pragma omp parallel for schedule(dynamic)
      for (size_t d = 0; d < DIM_U; ++d) {
        std::vector<double> temp(n + window_size - 1, 0.0);
        // Padding the temp array with the first and last values
        for (size_t i = 0; i < n; ++i)
          temp[i + window_size * 0.5] = xx[i](d);
        for (size_t i = 0; i < n; ++i) {
          double sum = 0.0;
          for (size_t j = 0; j < window_size; ++j) {
            sum += temp[i + j] * window[j];
          }
          xx_mean[i](d) = sum;
        }
        size_t n_conv = std::ceil(window_size / 2.0);
        xx_mean[0](d) *= window_size / n_conv;
        for (size_t i = 1; i < n_conv; ++i) {
          xx_mean[i](d) *= window_size / (i + n_conv);
          xx_mean[n - i - 1](d) *= window_size / (i + n_conv - (window_size % 2));
        }
      }
      return xx_mean;
    }

  public:
    /**
     * @brief Construct a new MPPIPathPlanner object
     *
     * @param param MPPIのパラメータ
     * @param f 運動学モデル
     */
    MPPIPathPlanner(param_t param, std::function<state_t(state_t, control_t, double)> f, bool lambda_auto_tuning = true) {
      f_                  = f;
      param_              = param;
      lambda_auto_tuning_ = lambda_auto_tuning;
      ganmma_             = param_.lambda * (1.0 - param_.alpha);
      // メモリ確保
      epsilon_.resize(param_.K);
      sample_path_.resize(param_.K);
      for (size_t i = 0; i < param_.K; ++i) {
        epsilon_[i].resize(param_.T);
        sample_path_[i].resize(param_.T);
      }
      cost_.resize(param_.K);
      weight_.resize(param_.K);
      u_.resize(param_.T);
      for (auto& u : u_)
        u = vec3_t::Zero(DIM_U, 1);
      u_pre_     = u_;
      u_nominal_ = u_;
      opt_path_.resize(param_.T);
      // inverse calculation
      inv_sigma_  = param_.sigma.inverse();
      inv_lambda_ = 1.0 / param_.lambda;
      eta_max_    = 0.0;
    }
    /**
     * @brief ロガーの設定
     * @param logger common_utils::Logger&
     */
    void set_logger(common_utils::Logger& logger) { this->logger = logger; }
    /**
     * @brief 制御入力の制限設定
     *
     * @param min 最小値
     * @param max 最大値
     */
    void set_velocity_limit(std::array<double, 3> min, std::array<double, 3> max) {
      VEL_MAX = max;
      VEL_MIN = min;
    }
    /**
     * @brief グリッドマップの設定
     *
     * @param map グリッドマップ
     */
    void set_map(const ext::GridMap& map) { map_ = std::make_shared<ext::GridMap>(map); }
    /**
     * @brief ノミナルシーケンスの設定
     *
     * @param u ノミナルシーケンス(制御入力系列)
     */
    void set_nominal_sqeuence(const std::vector<control_t>& u) { u_nominal_ = u; }
    /**
     * @brief 最適化計算
     *
     * @param x_t 現在の状態
     * @param x_tar 目標地点の状態
     * @return std::vector<control_t> 制御入力
     */
    std::vector<control_t> solve(state_t x_t, state_t x_tar) {
      double ts              = omp_get_wtime();
      x_t(5)                 = common_utils::normalize_angle(x_t(5));
      u_                     = u_pre_;
      Eigen::Vector2d diff_T = (x_tar - x_t).tail(3).head(2);
      double dist            = diff_T.norm();
      if (dist < param_.terminal_distance) {
        std::cout << logger.INFO() << "terminal mode" << common_utils::Logger::endl;
      } else {
        if (!param_.holonomic) x_tar(5) = std::atan2(diff_T(1), diff_T(0)); // 終端まではゴール方向を向くようにする
      }
      std::cout << logger.DEBUG() << "target angle:" << x_tar(5) << common_utils::Logger::endl;
      // サンプルとコストの計算
#pragma omp parallel for schedule(dynamic)
      for (size_t k = 0; k < param_.K; ++k) {
        cost_[k]  = 0.0;
        state_t x = x_t;
        for (size_t t = 1; t < param_.T + 1; ++t) {
          // ノイズ生成
          epsilon_[k][t - 1] = noise();
          // ノイズ付き制御入力計算
          control_t v = u_[t - 1] + epsilon_[k][t - 1];
          if (k == 0) v = vec3_t::Zero(DIM_U, 1);
          if (k < (1.0 - param_.J) * param_.K && k != 0) v = epsilon_[k][t - 1];
          // 状態計算
          x = f_(x, clamp(v), param_.dt);
          // ステージコスト計算
          cost_[k] += C(x, v, x_tar) + ganmma_ * (u_[t - 1] - u_nominal_[t - 1]).transpose() * inv_sigma_ * v; // ステージコスト
          // debug
          sample_path_[k][t - 1] = x;
        }
        // 終端コスト計算
        cost_[k] += phi(x, x_tar);
      }
      calc_weight(cost_);
      std::vector<control_t> w_epsilon(param_.T);
      // #pragma omp parallel for schedule(dynamic)
      for (size_t t = 0; t < param_.T; ++t) {
        w_epsilon[t] = vec3_t::Zero(DIM_U, 1);
        for (size_t k = 0; k < param_.K; ++k)
          w_epsilon[t] += weight_[k] * epsilon_[k][t];
      }
      w_epsilon = moveing_average(w_epsilon, param_.window_size);
      state_t x = x_t;
      for (size_t t = 0; t < param_.T; ++t) {
        u_[t]        = clamp(u_[t] + w_epsilon[t]);
        x            = f_(x, u_[t], param_.dt);
        opt_path_[t] = x;
      }
      // 前回の制御入力シーケンスを更新（左に1ステップシフト）
      size_t U_N = u_.size();
      std::copy(u_.begin() + 1, u_.end(), u_pre_.begin());
      u_pre_[U_N - 1] = u_[U_N - 1];
      solve_time_     = omp_get_wtime() - ts;
      std::cout << logger.INFO() << "solve time:" << solve_time_ << "[s]" << common_utils::Logger::endl;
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
    /**
     * @brief サンプル経路の取得
     *
     * @return std::vector<std::vector<state_t>> サンプル経路
     */
    std::vector<std::vector<state_t>> get_sample_path() { return sample_path_; }
    /**
     * @brief コストの取得
     *
     * @return std::vector<double> コスト
     */
    std::vector<double> get_cost() { return cost_; }
  };
} // namespace MPPI
