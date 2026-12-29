#pragma once

#include <algorithm>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include "mpc_navigation/core/local_planner/base_path_planner.hpp"
#include "mpc_navigation/core/local_planner/ilqr.hpp"
#include "mpc_navigation/core/local_planner/mppi.hpp"
#include "mpc_navigation/core/local_planner/param.hpp"

namespace mpc_nav_core {

  template <const size_t DIM_U, const size_t DIM_X, typename Scalar = double>
  class PlannerFactory {
  public:
    using PlannerPtr = std::shared_ptr<BasePathPlanner<DIM_U, DIM_X, Scalar>>;
    using DynamicsFn = typename BasePathPlanner<DIM_U, DIM_X, Scalar>::DynamicsFn;
    using CreatorFn  = std::function<PlannerPtr(const param_t<DIM_U, DIM_X>&, DynamicsFn)>;

    static PlannerPtr create(const std::string& planner_type, const param_t<DIM_U, DIM_X>& param, DynamicsFn dynamics_fn) {
      const auto& registry = get_registry();
      auto it              = registry.find(planner_type);
      if (it == registry.end()) {
        throw std::invalid_argument("Unknown planner_type: '" + planner_type + "'. Available planners: " + available_planners_str());
      }
      return it->second(param, std::move(dynamics_fn));
    }

    static bool is_supported(const std::string& planner_type) {
      const auto& registry = get_registry();
      return registry.find(planner_type) != registry.end();
    }

    static std::vector<std::string> available_planners() {
      std::vector<std::string> names;
      const auto& registry = get_registry();
      names.reserve(registry.size());
      for (const auto& entry : registry) {
        names.push_back(entry.first);
      }
      std::sort(names.begin(), names.end());
      return names;
    }

    static std::string available_planners_str() {
      const auto names = available_planners();
      std::string out;
      for (size_t i = 0; i < names.size(); ++i) {
        if (i > 0) out += ", ";
        out += names[i];
      }
      return out;
    }

    static void register_planner(const std::string& planner_type, CreatorFn creator) { get_registry()[planner_type] = std::move(creator); }

  private:
    static std::unordered_map<std::string, CreatorFn>& get_registry() {
      static std::unordered_map<std::string, CreatorFn> registry = {
          {"mppi",
           [](const param_t<DIM_U, DIM_X>& param, DynamicsFn f) -> PlannerPtr {
             return std::make_shared<MPPIPathPlanner<DIM_U, DIM_X, Scalar>>(param, std::move(f));
           }},
          {"ilqr",
           [](const param_t<DIM_U, DIM_X>& param, DynamicsFn f) -> PlannerPtr {
             return std::make_shared<iLQRPathPlanner<DIM_U, DIM_X, Scalar>>(param, std::move(f));
           }},
      };
      return registry;
    }
  };

} // namespace mpc_nav_core
