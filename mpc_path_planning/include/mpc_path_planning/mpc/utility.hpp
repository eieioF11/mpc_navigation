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

#define LOG_LEVEL_ERROR 3
#define LOG_LEVEL_WARN 2
#define LOG_LEVEL_INFO 1

// #define LOG_LEVEL LOG_LEVEL_INFO
#define LOG_LEVEL 0

namespace MPC {
  constexpr int DIM_U = 3;
  constexpr int DIM_X = 6;
  typedef Eigen::Matrix<double, DIM_U, 1> vec3_t;
  typedef Eigen::Matrix<double, DIM_X, 1> vec6_t;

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

  /**
   * @brief log_info
   *
   * @param fmt
   * @param args
   * @return std::string
   */
  template <class... Args>
  inline void log_info(const char* fmt, Args... args) {
#if LOG_LEVEL <= LOG_LEVEL_INFO
    size_t len = std::snprintf(nullptr, 0, fmt, args...);
    std::string buf;
    buf.resize(len);
    std::snprintf(buf.data(), len + 1, fmt, args...);
    std::cout << "[info] " << buf << std::endl;
#endif
  }

  /**
   * @brief log_warn
   *
   * @param fmt
   * @param args
   * @return std::string
   */
  template <class... Args>
  inline void log_warn(const char* fmt, Args... args) {
#if LOG_LEVEL <= LOG_LEVEL_WARN
    size_t len = std::snprintf(nullptr, 0, fmt, args...);
    std::string buf;
    buf.resize(len);
    std::snprintf(buf.data(), len + 1, fmt, args...);
    std::cout << "[warn] " << buf << std::endl;
#endif
  }

  /**
   * @brief log_error
   *
   * @param fmt
   * @param args
   * @return std::string
   */
  template <class... Args>
  inline void log_error(const char* fmt, Args... args) {
#if LOG_LEVEL <= LOG_LEVEL_ERROR
    size_t len = std::snprintf(nullptr, 0, fmt, args...);
    std::string buf;
    buf.resize(len);
    std::snprintf(buf.data(), len + 1, fmt, args...);
    std::cout << "[error] " << buf << std::endl;
#endif
  }

} // namespace MPC
