#pragma once

#include <array>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/local_planner/param.hpp"
#include "mpc_navigation/core/types/grid_map.hpp"

namespace mpc_nav_core {

  template <const size_t DIM_U, const size_t DIM_X, typename Scalar = double>
  class BasePathPlanner {
  public:
    using control_t     = Eigen::Matrix<Scalar, DIM_U, 1>;
    using state_t       = Eigen::Matrix<Scalar, DIM_X, 1>;
    using FxMat         = Eigen::Matrix<Scalar, DIM_X, DIM_X>;
    using FuMat         = Eigen::Matrix<Scalar, DIM_X, DIM_U>;
    using DynamicsFn    = std::function<state_t(state_t, control_t, Scalar)>;
    using DynamicsJacFn = std::function<void(const state_t&, const control_t&, Scalar, FxMat&, FuMat&)>;

    /**
     * @brief Virtual destructor
     */
    virtual ~BasePathPlanner() = default;

    /**
     * @brief Get the identifier name of the planner
     * @return Planner name string
     */
    virtual std::string name() const                                                       = 0;

    /**
     * @brief Set lower and upper bounds on the control inputs
     * @param min Minimum allowed control input values for each dimension
     * @param max Maximum allowed control input values for each dimension
     */
    virtual void set_u_limit(std::array<Scalar, DIM_U> min, std::array<Scalar, DIM_U> max) = 0;

    /**
     * @brief Set the occupancy or cost grid map used for obstacle avoidance
     * @param map Grid map representing the environment
     */
    virtual void set_map(const GridMap& map)                                               = 0;

    /**
     * @brief Set the nominal control sequence used to warm-start or regularize optimization
     * @param u Nominal control trajectory over the planning horizon
     */
    virtual void set_nominal_sequence(const std::vector<control_t>& u)                     = 0;

    /**
     * @brief Set an optional analytic dynamics Jacobian callback
     */
    virtual void set_dynamics_jacobian(DynamicsJacFn /*jac_fn*/) {}

    /**
     * @brief Reset internal planner state and warm-start buffers
     */
    virtual void reset()                                                                   = 0;

    /**
     * @brief Solve the local trajectory optimization problem from current state to target state
     * @param x_t Current robot state vector
     * @param x_tar Target robot state vector
     * @return Optimized sequence of control inputs over the planning horizon
     */
    virtual std::vector<control_t> solve(state_t x_t, state_t x_tar)                       = 0;

    /**
     * @brief Get the computation time of the most recent solve call
     * @return Solve duration in seconds
     */
    virtual Scalar get_solve_time() const                                    = 0;

    /**
     * @brief Get the predicted state trajectory corresponding to the optimal control sequence
     * @return Const reference to the optimal state trajectory
     */
    virtual const std::vector<state_t>& get_opt_path() const                 = 0;

    /**
     * @brief Get the sampled rollout trajectories generated during planning
     * @return Const reference to the collection of sampled state trajectories
     */
    virtual const std::vector<std::vector<state_t>>& get_sample_path() const = 0;

    /**
     * @brief Get the cost values associated with the optimization or sampled trajectories
     * @return Const reference to the vector of cost values
     */
    virtual const std::vector<Scalar>& get_cost() const                      = 0;
  };

} // namespace mpc_nav_core
