#pragma once
// std
#include <algorithm>
#include <chrono>
#include <cmath>
#include <execution>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
// OpenMP
#include <omp.h>
// Eigen
#include <Eigen/Dense>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// common_utils
#include "common_utils/common_utils.hpp"
#include "common_utils/ext/grid_map.hpp"

namespace planner {
  class GridPathPlanner {
  public:
    GridPathPlanner() {
      logger_ = spdlog::get("GridPathPlanner");
      if (!logger_) {
        logger_ = spdlog::stdout_color_mt("GridPathPlanner");
      }
    }
    void set_map(const ext::GridMap& map) { map_ = std::make_shared<ext::GridMap>(map); }
    virtual std::vector<Eigen::Vector2d> planning(const Eigen::Vector2d& start, const Eigen::Vector2d& end) = 0;
    void set_timer(const std::function<double()>& t) { timer_ = t; } // timer = [&]() { return now().seconds(); };
    void set_time_out(double t) { TIME_OUT = t; }
    virtual void reset() { time_out_ = false; }
    bool time_out() { return time_out_; }
    void set_log_level(spdlog::level::level_enum log_level) {
      if (logger_) logger_->set_level(log_level);
    }

  protected:
    // log
    std::shared_ptr<spdlog::logger> logger_;
    double TIME_OUT = 10000.0;
    bool time_out_  = false;
    double start_time_;
    std::function<double()> timer_;
    const std::array<Eigen::Vector2d, 8> nb = {Eigen::Vector2d(1, 0), Eigen::Vector2d(0, 1),  Eigen::Vector2d(-1, 0),  Eigen::Vector2d(0, -1),
                                               Eigen::Vector2d(1, 1), Eigen::Vector2d(-1, 1), Eigen::Vector2d(-1, -1), Eigen::Vector2d(1, -1)};
    std::shared_ptr<ext::GridMap> map_;

    struct GridNode {
      bool operator==(const GridNode& gnode) { return pos == gnode.pos; }
      bool operator==(const Eigen::Vector2d& v) { return pos == v; }
      bool operator<(const GridNode& gnode) { return hcost + cost < gnode.hcost + gnode.cost; }
      Eigen::Vector2d pos, parent;
      int cost, hcost;
      int score() { return cost + hcost; }
    };

    template <typename T>
    inline bool in_range_open(T x, T min, T max) {
      return ((min < x && x < max) ? true : false);
    }

    inline bool is_valid_(const Eigen::Vector2d& pos, size_t col, size_t row) {
      if (in_range_open<int>(pos.x(), -1, col) && in_range_open<int>(pos.y(), -1, row)) return true;
      return false;
    }

    inline bool in_map_bounds(const Eigen::Vector2d& pos, const ext::GridMap& map) {
      return is_valid_(pos, map.col(), map.row());
    }

    inline bool is_correct_step(const Eigen::Vector2d& pos, const ext::GridMap& map) {
      if (in_map_bounds(pos, map)) {
        if (!map.is_wall(pos) && map.at(pos) < 95) return true;
      }
      return false;
    }

    inline int dist(const Eigen::Vector2d& pos, const Eigen::Vector2d& end) { // マンハッタン距離を斜め移動ありを考慮
      Eigen::Vector2d diff = end - pos;
      return std::max(std::abs(diff.x()), std::abs(diff.y()));
    }

    inline bool exist(std::list<GridNode>& open, std::list<GridNode>& closed, const Eigen::Vector2d& p, int cost) {
      std::list<GridNode>::iterator i;
      i = std::find(std::execution::par_unseq, closed.begin(), closed.end(), p);
      if (i != closed.end()) { // 既にclosed内に存在する
        if ((*i).cost + (*i).hcost < cost)
          return true; // 存在するのでtrueを返す
        else {
          closed.erase(i);
          return false;
        } // 存在するが新しく見つかったほうがコストが小さいので書き換えるために消して、falseを返す
      }
      i = std::find(std::execution::par_unseq, open.begin(), open.end(), p);
      if (i != open.end()) { // open内に存在する
        if ((*i).cost + (*i).hcost < cost)
          return true; // 上に同じ
        else {
          open.erase(i);
          return false;
        }
      }
      return false; // 存在しない
    }

    void init_timeout_check() {
      start_time_ = timer_();
      time_out_   = false;
    }

    bool check_time_out() {
      double time = timer_() - start_time_;
      if (time > TIME_OUT) {
        logger_->error("path planning timeout");
        time_out_ = true;
        return true;
      }
      return false;
    }
  };

} // namespace planner