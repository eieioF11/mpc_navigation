#pragma once
#include "grid_path_planner.hpp"

namespace planner {
  class WavePropagation : public GridPathPlanner {
  private:
    bool use_dist_map_;
    std::vector<std::vector<int>> costs_mat_;

  public:
    WavePropagation(bool use_dist_map = false) : GridPathPlanner() { use_dist_map_ = use_dist_map; }
    std::vector<Eigen::Vector2d> planning(const Eigen::Vector2d& start, const Eigen::Vector2d& end) {
      std::vector<Eigen::Vector2d> path;
      if (!map_) {
        std::cout << common_utils::LogLevel::ERROR << "grid map is not set" << common_utils::Logger::endl;
        return path;
      }
      Eigen::Vector2d start_v = map_->get_grid_pos(start);
      Eigen::Vector2d end_v   = map_->get_grid_pos(end);
      if (!map_->is_contain(start_v) || !map_->is_contain(end_v)) {
        path.push_back(start);
        return path;
      }

      if (common_utils::approx_eq<double>(start, end)) {
        path.push_back(start);
        return path;
      }
      costs_mat_.clear();
      costs_mat_.resize(map_->row());
      for (auto& r : costs_mat_)
        r.resize(map_->col());

      auto costs = [&](int x, int y) -> int& { return costs_mat_.at(y).at(x); };

      std::list<GridNode> nodes = {}, new_nodes = {};

      GridNode enode;
      enode.pos  = end_v;
      enode.cost = 1;
      nodes.push_back(enode);
      costs(end_v.x(), end_v.y()) = enode.cost;

      // propagate a wave
      auto exist_wp = [&costs](const Eigen::Vector2d& p) { return costs(p.x(), p.y()) != 0; };
      init_timeout_check();
      while (!nodes.empty()) {
        if (check_time_out()) {
          std::vector<Eigen::Vector2d> dpath;
          dpath.push_back(start);
          return dpath;
        }
        for (auto& n : nodes) {
          for (size_t i = 0; i < 4; i++) {
            Eigen::Vector2d pos = n.pos + nb[i];
            if (is_correct_step(pos, *map_)) // コストが0のとき
            {
              if (!exist_wp(pos)) {
                int new_cost;
                if (use_dist_map_)
                  new_cost = n.cost + 1 + 2 * map_->at(pos); // コストに距離場の値追加
                else
                  new_cost = n.cost + 1;
                costs(pos.x(), pos.y()) = new_cost;
                GridNode nnode;
                nnode.pos  = pos;
                nnode.cost = new_cost;
                new_nodes.push_back(nnode);
              }
            }
          }
        }

        nodes.clear();
        nodes.insert(nodes.begin(), new_nodes.begin(), new_nodes.end());
        new_nodes.clear();
      }

      // create path
      Eigen::Vector2d look = start_v;
      std::array<int, 8> nb_costs;

      // 壁の部分はコスト0&nb_costsの書き換えを行わないため壁側に進むのを防ぐ
      for (auto& c : nb_costs)
        c = costs(look.x(), look.y());

      while (look != end_v) {
        size_t correct_step_count = 0;
        for (size_t i = 0; i < 8; i++) {
          Eigen::Vector2d neighbor = look + nb[i];
          if (is_correct_step(neighbor, *map_)) {
            int cost = costs(neighbor.x(), neighbor.y());
            if (cost != 0) {
              correct_step_count++;
              nb_costs[i] = cost;
            }
          }
        }

        if (correct_step_count == 0) {
          // no exist path
          std::cout << common_utils::LogLevel::ERROR << "no exist path" << common_utils::Logger::endl;
          return std::vector<Eigen::Vector2d>();
        }

        auto min_it = std::min_element(nb_costs.begin(), nb_costs.end());
        look += nb[std::distance(nb_costs.begin(), min_it)];
        path.push_back(map_->grid_to_pos(look));
      }

      return std::vector<Eigen::Vector2d>();
    }
  };
} // namespace planner