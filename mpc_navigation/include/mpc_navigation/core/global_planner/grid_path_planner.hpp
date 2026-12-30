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
    /**
     * @brief Default constructor initializing the planner with a steady-clock timer
     */
    GridPathPlanner() {
      timer_ = []() -> double {
        using clock = std::chrono::steady_clock;
        return std::chrono::duration<double>(clock::now().time_since_epoch()).count();
      };
    }

    /**
     * @brief Virtual destructor
     */
    virtual ~GridPathPlanner() = default;

    /**
     * @brief Set the 2D grid map used for path planning
     * @param map 2D occupancy/cost grid map
     */
    void set_map(const GridMap& map) { map_ = std::make_shared<GridMap>(map); }

    /**
     * @brief Plan a 2D collision-free path from start to end in world coordinates
     * @param start Start position in world coordinates [x, y]
     * @param end Goal position in world coordinates [x, y]
     * @return Sequence of 2D waypoints in world coordinates
     */
    virtual std::vector<Eigen::Vector2d> planning(const Eigen::Vector2d& start, const Eigen::Vector2d& end) = 0;

    /**
     * @brief Set a custom timer callback for timeout detection
     * @param t Callable returning current time in seconds
     */
    void set_timer(const std::function<double()>& t) { timer_ = t; }

    /**
     * @brief Set the maximum planning timeout duration
     * @param t Timeout duration in seconds
     */
    void set_time_out(double t) { time_out_sec_ = t; }

    /**
     * @brief Reset planner internal timeout status
     */
    virtual void reset() { time_out_ = false; }

    /**
     * @brief Check whether the last planning call exceeded the timeout
     * @return True if the last planning call timed out, false otherwise
     */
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
      /**
       * @brief Compare two grid nodes for equality by grid position
       * @param gnode Other grid node to compare against
       * @return True if both nodes have the same grid position, false otherwise
       */
      bool operator==(const GridNode& gnode) const { return pos == gnode.pos; }

      /**
       * @brief Compare this grid node's position with a 2D position vector
       * @param v Target grid position [x, y]
       * @return True if the node's position equals v, false otherwise
       */
      bool operator==(const Eigen::Vector2d& v) const { return pos == v; }

      /**
       * @brief Compare two grid nodes by total score (g-cost + h-cost)
       * @param gnode Other grid node to compare against
       * @return True if this node has a strictly smaller total score than gnode
       */
      bool operator<(const GridNode& gnode) const { return hcost + cost < gnode.hcost + gnode.cost; }
      Eigen::Vector2d pos    = Eigen::Vector2d::Zero();
      Eigen::Vector2d parent = Eigen::Vector2d::Zero();
      int cost               = 0;
      int hcost              = 0;

      /**
       * @brief Get the total f-score (accumulated cost plus heuristic cost)
       * @return Sum of cost and hcost
       */
      int score() const { return cost + hcost; }
    };

    /**
     * @brief Check whether a value lies strictly inside an open interval (min_v, max_v)
     * @param x Value to test
     * @param min_v Exclusive lower bound
     * @param max_v Exclusive upper bound
     * @return True if min_v < x < max_v, false otherwise
     */
    template <typename T>
    static inline bool in_range_open(T x, T min_v, T max_v) {
      return (min_v < x && x < max_v);
    }

    /**
     * @brief Check whether rounded grid coordinates fall within the given grid dimensions
     * @param pos Grid coordinates [x, y]
     * @param col Grid width (number of columns)
     * @param row Grid height (number of rows)
     * @return True if pos is within [0, col) x [0, row), false otherwise
     */
    static inline bool is_valid_(const Eigen::Vector2d& pos, size_t col, size_t row) {
      return in_range_open<int>(static_cast<int>(std::llround(pos.x())), -1, static_cast<int>(col)) &&
             in_range_open<int>(static_cast<int>(std::llround(pos.y())), -1, static_cast<int>(row));
    }

    /**
     * @brief Check whether grid coordinates lie within the bounds of the grid map
     * @param pos Grid coordinates [x, y]
     * @param map Reference grid map
     * @return True if pos is inside map bounds, false otherwise
     */
    static inline bool in_map_bounds(const Eigen::Vector2d& pos, const GridMap& map) {
      return is_valid_(pos, map.col(), map.row());
    }

    /**
     * @brief Check whether a grid cell is in bounds and traversable (not a wall and cost < 95)
     * @param pos Grid coordinates [x, y]
     * @param map Reference grid map
     * @return True if the cell can be stepped into, false otherwise
     */
    static inline bool is_correct_step(const Eigen::Vector2d& pos, const GridMap& map) {
      if (in_map_bounds(pos, map)) {
        if (!map.is_wall(pos) && map.at(pos) < 95) return true;
      }
      return false;
    }

    /**
     * @brief Compute Chebyshev (L-infinity) grid distance between two grid positions
     * @param pos Current grid position [x, y]
     * @param end Target grid position [x, y]
     * @return Integer Chebyshev distance between pos and end
     */
    static inline int dist(const Eigen::Vector2d& pos, const Eigen::Vector2d& end) {
      const Eigen::Vector2d diff = end - pos;
      return static_cast<int>(std::max(std::abs(diff.x()), std::abs(diff.y())));
    }

    /**
     * @brief Check if a better-scoring node at position p already exists in open or closed lists, erasing any worse duplicate
     * @param open Open list of search nodes (may have a worse duplicate erased)
     * @param closed Closed list of search nodes (may have a worse duplicate erased)
     * @param p Grid position to check
     * @param cost Candidate total f-score for position p
     * @return True if an existing node at p has a strictly lower score than cost, false otherwise
     */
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

    /**
     * @brief Record the planning start time and clear the timeout flag
     */
    void init_timeout_check() {
      start_time_ = timer_ ? timer_() : 0.0;
      time_out_   = false;
    }

    /**
     * @brief Check whether elapsed planning time has exceeded the configured timeout
     * @return True if planning has timed out, false otherwise
     */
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
