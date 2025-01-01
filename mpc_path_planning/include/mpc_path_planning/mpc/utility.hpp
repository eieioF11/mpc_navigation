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
#include <sstream>
#include <stdio.h>
#include <unistd.h>
#include <vector>
// OpenMP
#include <omp.h>
// Eigen
#include <Eigen/Dense>
// casadi
#include "casadi/casadi.hpp"

namespace MPC {
  template <typename FLOATING_TYPE = double>
  inline void set_value(casadi::DM& dm, const std::vector<FLOATING_TYPE>& value, size_t start_index = 0) {
    std::copy(value.data(), value.data() + value.size(), dm.ptr() + start_index);
  }

  template <typename FLOATING_TYPE = double>
  inline void set_value(casadi::DM& dm, const Eigen::VectorX<FLOATING_TYPE>& value) {
    std::copy(value.data(), value.data() + value.size(), dm.ptr());
  }

  template <typename FLOATING_TYPE = double>
  inline casadi::DM set_value(const std::vector<FLOATING_TYPE>& value) {
    casadi::DM dm = casadi::DM::zeros(value.size());
    std::copy(value.data(), value.data() + value.size(), dm.ptr());
    return dm;
  }

  template <typename FLOATING_TYPE = double>
  inline casadi::DM set_value(const Eigen::VectorX<FLOATING_TYPE>& value) {
    casadi::DM dm = casadi::DM::zeros(value.size());
    std::copy(value.data(), value.data() + value.size(), dm.ptr());
    return dm;
  }

} // namespace MPC
