#pragma once
#include "grid_path_planner.hpp"

namespace planner {
  class ExtensionAStar : public GridPathPlanner {
    double weight_ = 0.04;

  public:
    ExtensionAStar() : GridPathPlanner() {}                                 // 入力するマップは0~100の距離場
    ExtensionAStar(double weight) : GridPathPlanner() { weight_ = weight; } // 入力するマップは0~100の距離場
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

      std::list<GridNode> open;
      std::list<GridNode> closed;
      GridNode sn;
      sn.pos    = start_v;
      sn.parent = start_v;
      sn.cost   = 0;
      sn.hcost  = dist(start_v, end_v);
      // first step open
      open.push_back(sn);
      init_timeout_check();
      while (!open.empty()) {
        if (check_time_out()) {
          std::vector<Eigen::Vector2d> dpath;
          dpath.push_back(start);
          return dpath;
        }
        // 基準ノードを選ぶ
        auto min_itr =
            std::min_element(std::execution::par_unseq, open.begin(), open.end(), [&](GridNode& a, GridNode& b) { return a.score() < b.score(); });
        // スコア最小ノードを基準にする
        GridNode n = *min_itr;
        open.erase(min_itr);
        // 基準ノードをクローズ
        closed.push_back(n);
        // 基準ノードから8方向オープン
        for (const Eigen::Vector2d& d : nb) {
          Eigen::Vector2d np = n.pos + d;
          if (common_utils::approx_eq<double>(np, end_v)) {
            path.push_back(map_->grid_to_pos(np));
            // closedから逆順にパスを取得
            Eigen::Vector2d parent = closed.back().pos;
            for (auto it = closed.rbegin(); it != closed.rend(); it++) {
              if (common_utils::approx_eq<double>((*it).pos, parent)) {
                path.insert(path.begin(), map_->grid_to_pos((*it).pos));
                parent = (*it).parent;
              }
            }
            return path;
          }
          if (is_correct_step(np, *map_)) {
            GridNode nn;
            nn.pos         = np;
            nn.parent      = n.pos;
            int dist_score = (int)std::round(weight_ * map_->at(nn.pos));
            if (dist_score < 0) dist_score = 0;
            nn.cost  = n.cost + 3 + dist_score; // コストに距離場の値追加
            nn.hcost = dist(np, end_v);
            if (!exist(open, closed, nn.pos, nn.cost + nn.hcost)) open.push_front(nn);
          }
        }
      }
      return std::vector<Eigen::Vector2d>();
    }
  };
} // namespace planner