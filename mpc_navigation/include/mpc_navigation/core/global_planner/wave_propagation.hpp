#pragma once

#include "mpc_navigation/core/global_planner/grid_path_planner.hpp"

namespace mpc_nav_core {

  class WavePropagation : public GridPathPlanner {
  private:
    bool use_dist_map_ = false;
    std::vector<std::vector<int>> costs_mat_;

  public:
    /**
     * @brief Construct a WavePropagation grid path planner
     * @param use_dist_map If true, weight wavefront expansion steps by grid cell cost values
     */
    explicit WavePropagation(bool use_dist_map = false) : GridPathPlanner(), use_dist_map_(use_dist_map) {}

    /**
     * @brief Plan a 2D collision-free path from start to end via backward wave propagation and gradient descent
     * @param start Start position in world coordinates [x, y]
     * @param end Goal position in world coordinates [x, y]
     * @return Sequence of 2D waypoints in world coordinates, or empty vector if unreachable
     */
    std::vector<Eigen::Vector2d> planning(const Eigen::Vector2d& start, const Eigen::Vector2d& end) override {
      std::vector<Eigen::Vector2d> path;
      if (!map_ || map_->empty()) {
        return path;
      }
      const Eigen::Vector2d start_v = map_->get_grid_pos(start);
      const Eigen::Vector2d end_v   = map_->get_grid_pos(end);
      if (!in_map_bounds(start_v, *map_) || !in_map_bounds(end_v, *map_)) {
        path.push_back(start);
        return path;
      }

      if (math::approx_eq_vec(start, end) || math::approx_eq_vec(start_v, end_v)) {
        path.push_back(start);
        return path;
      }

      costs_mat_.assign(map_->row(), std::vector<int>(map_->col(), 0));
      auto costs = [&](int x, int y) -> int& { return costs_mat_.at(static_cast<size_t>(y)).at(static_cast<size_t>(x)); };

      std::list<GridNode> nodes;
      std::list<GridNode> new_nodes;

      GridNode enode;
      enode.pos  = end_v;
      enode.cost = 1;
      nodes.push_back(enode);
      costs(static_cast<int>(end_v.x()), static_cast<int>(end_v.y())) = enode.cost;

      auto exist_wp = [&costs](const Eigen::Vector2d& p) { return costs(static_cast<int>(p.x()), static_cast<int>(p.y())) != 0; };
      init_timeout_check();
      while (!nodes.empty()) {
        if (check_time_out()) {
          return {start};
        }
        for (const auto& n : nodes) {
          for (size_t i = 0; i < 4; ++i) {
            const Eigen::Vector2d pos = n.pos + nb[i];
            if (is_correct_step(pos, *map_) && !exist_wp(pos)) {
              const int new_cost = use_dist_map_ ? (n.cost + 1 + 2 * std::max<int>(0, map_->at(pos))) : (n.cost + 1);
              costs(static_cast<int>(pos.x()), static_cast<int>(pos.y())) = new_cost;
              GridNode nnode;
              nnode.pos  = pos;
              nnode.cost = new_cost;
              new_nodes.push_back(nnode);
            }
          }
        }
        nodes.swap(new_nodes);
        new_nodes.clear();
      }

      // Reconstruct path from start to goal by gradient descent on wave cost
      Eigen::Vector2d look = start_v;
      path.push_back(map_->grid_to_pos(look));
      const size_t max_steps = map_->row() * map_->col();
      size_t steps           = 0;

      while (!math::approx_eq_vec(look, end_v) && steps < max_steps) {
        ++steps;
        int best_cost         = std::numeric_limits<int>::max();
        int best_dir          = -1;
        const int cur_cost    = costs(static_cast<int>(look.x()), static_cast<int>(look.y()));

        for (size_t i = 0; i < 8; ++i) {
          const Eigen::Vector2d neighbor = look + nb[i];
          if (is_correct_step(neighbor, *map_) || math::approx_eq_vec(neighbor, end_v)) {
            const int c = costs(static_cast<int>(neighbor.x()), static_cast<int>(neighbor.y()));
            if (c != 0 && c < best_cost && (cur_cost == 0 || c < cur_cost)) {
              best_cost = c;
              best_dir  = static_cast<int>(i);
            }
          }
        }

        if (best_dir < 0) {
          return {};
        }

        look += nb[static_cast<size_t>(best_dir)];
        path.push_back(map_->grid_to_pos(look));
      }

      return math::approx_eq_vec(look, end_v) ? path : std::vector<Eigen::Vector2d>();
    }
  };

} // namespace mpc_nav_core
