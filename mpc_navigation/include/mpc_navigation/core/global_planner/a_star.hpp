#pragma once

#include "mpc_navigation/core/global_planner/grid_path_planner.hpp"

namespace mpc_nav_core {

  class AStar : public GridPathPlanner {
  public:
    /**
     * @brief Default constructor for the A* grid path planner
     */
    AStar() : GridPathPlanner() {}

    /**
     * @brief Plan a 2D collision-free path from start to end using A* search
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

      std::list<GridNode> open;
      std::list<GridNode> closed;
      GridNode sn;
      sn.pos    = start_v;
      sn.parent = start_v;
      sn.cost   = 0;
      sn.hcost  = dist(start_v, end_v);
      open.push_back(sn);
      init_timeout_check();

      while (!open.empty()) {
        if (check_time_out()) {
          return {start};
        }
        auto min_itr = std::min_element(open.begin(), open.end(), [](const GridNode& a, const GridNode& b) { return a.score() < b.score(); });
        GridNode n   = *min_itr;
        open.erase(min_itr);
        closed.push_back(n);

        for (const Eigen::Vector2d& d : nb) {
          const Eigen::Vector2d np = n.pos + d;
          if (math::approx_eq_vec(np, end_v)) {
            path.push_back(map_->grid_to_pos(np));
            Eigen::Vector2d parent = closed.back().pos;
            for (auto it = closed.rbegin(); it != closed.rend(); ++it) {
              if (math::approx_eq_vec((*it).pos, parent)) {
                path.insert(path.begin(), map_->grid_to_pos((*it).pos));
                parent = (*it).parent;
              }
            }
            return path;
          }
          if (is_correct_step(np, *map_)) {
            GridNode nn;
            nn.pos                   = np;
            nn.parent                = n.pos;
            nn.cost                  = n.cost + 3;
            const Eigen::Vector2d d1 = n.pos - n.parent;
            const Eigen::Vector2d d2 = nn.pos - nn.parent;
            if (d1.x() != d2.x()) nn.cost++;
            if (d1.y() != d2.y()) nn.cost++;
            nn.hcost = dist(np, end_v);
            if (!exist(open, closed, nn.pos, nn.cost + nn.hcost)) open.push_front(nn);
          }
        }
      }
      return {};
    }
  };

} // namespace mpc_nav_core
