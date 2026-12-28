#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <list>
#include <memory>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/types/grid_map.hpp"
#include "mpc_navigation/core/types/math_utils.hpp"

namespace mpc_nav_core {

  class GridPathPlanner {
  public:
    GridPathPlanner() {
      timer_ = []() -> double {
        using clock = std::chrono::steady_clock;
        return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
      };
    }

    virtual ~GridPathPlanner() = default;

    void set_map(const GridMap& map) { map_ = std::make_shared<GridMap>(map); }
    virtual std::vector<Eigen::Vector2d> planning(const Eigen::Vector2d& start, const Eigen::Vector2d& end) = 0;
    void set_timer(const std::function<double()>& t) { timer_ = t; }
    void set_time_out(double t) { time_out_sec_ = t; }
    virtual void reset() { time_out_ = false; }
    bool time_out() const { return time_out_; }

  protected:
    double time_out_sec_ = 10000.0;
    bool time_out_       = false;
    double start_time_   = 0.0;
    std::function<double()> timer_;
    const std::array<Eigen::Vector2d, 8> nb = {Eigen::Vector2d(1, 0), Eigen::Vector2d(0, 1),  Eigen::Vector2d(-1, 0),  Eigen::Vector2d(0, -1),
                                               Eigen::Vector2d(1, 1), Eigen::Vector2d(-1, 1), Eigen::Vector2d(-1, -1), Eigen::Vector2d(1, -1)};
    std::shared_ptr<GridMap> map_;

    struct GridNode {
      bool operator==(const GridNode& gnode) const { return pos == gnode.pos; }
      bool operator==(const Eigen::Vector2d& v) const { return pos == v; }
      bool operator<(const GridNode& gnode) const { return hcost + cost < gnode.hcost + gnode.cost; }
      Eigen::Vector2d pos    = Eigen::Vector2d::Zero();
      Eigen::Vector2d parent = Eigen::Vector2d::Zero();
      int cost               = 0;
      int hcost              = 0;
      int score() const { return cost + hcost; }
    };

    template <typename T>
    static inline bool in_range_open(T x, T min_v, T max_v) {
      return (min_v < x && x < max_v);
    }

    static inline bool is_valid_(const Eigen::Vector2d& pos, size_t col, size_t row) {
      return in_range_open<int>(static_cast<int>(std::llround(pos.x())), -1, static_cast<int>(col)) &&
             in_range_open<int>(static_cast<int>(std::llround(pos.y())), -1, static_cast<int>(row));
    }

    static inline bool in_map_bounds(const Eigen::Vector2d& pos, const GridMap& map) {
      return is_valid_(pos, map.col(), map.row());
    }

    static inline bool is_correct_step(const Eigen::Vector2d& pos, const GridMap& map) {
      if (in_map_bounds(pos, map)) {
        if (!map.is_wall(pos) && map.at(pos) < 95) return true;
      }
      return false;
    }

    static inline int dist(const Eigen::Vector2d& pos, const Eigen::Vector2d& end) {
      const Eigen::Vector2d diff = end - pos;
      return static_cast<int>(std::max(std::abs(diff.x()), std::abs(diff.y())));
    }

    static inline bool exist(std::list<GridNode>& open, std::list<GridNode>& closed, const Eigen::Vector2d& p, int cost) {
      auto i = std::find(closed.begin(), closed.end(), p);
      if (i != closed.end()) {
        if ((*i).cost + (*i).hcost < cost) {
          return true;
        }
        closed.erase(i);
        return false;
      }
      i = std::find(open.begin(), open.end(), p);
      if (i != open.end()) {
        if ((*i).cost + (*i).hcost < cost) {
          return true;
        }
        open.erase(i);
        return false;
      }
      return false;
    }

    void init_timeout_check() {
      start_time_ = timer_ ? timer_() : 0.0;
      time_out_   = false;
    }

    bool check_time_out() {
      if (!timer_) return false;
      const double elapsed = timer_() - start_time_;
      if (elapsed > time_out_sec_) {
        time_out_ = true;
        return true;
      }
      return false;
    }
  };

} // namespace mpc_nav_core
