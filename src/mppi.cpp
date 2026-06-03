// Copyright 2026 student
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "mppi_controller/mppi.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace mppi_controller
{
namespace
{
constexpr double kPi = 3.14159265358979323846;
}

MPPI::MPPI(const MPPIParameters & parameters)
: parameters_(parameters),
  generator_(std::random_device{}())
{
  reset();
}

void MPPI::setParameters(const MPPIParameters & parameters)
{
  parameters_ = parameters;
  reset();
}

const MPPIParameters & MPPI::parameters() const
{
  return parameters_;
}

void MPPI::reset()
{
  nominal_controls_.assign(
    static_cast<std::size_t>(std::max(1, parameters_.time_steps)), Control{});
}

RolloutResult MPPI::computeCommand(
  const State & state,
  const Control & current_velocity,
  const std::vector<PathPoint> & path,
  const CostFunction & cost_function)
{
  if (path.empty()) {
    return {{0.0, 0.0}, 0.0, {}};
  }

  const std::size_t horizon = nominal_controls_.size();
  std::normal_distribution<double> vx_noise(0.0, parameters_.vx_std);
  std::normal_distribution<double> wz_noise(0.0, parameters_.wz_std);

  std::vector<std::vector<Control>> noises(
    static_cast<std::size_t>(parameters_.batch_size), std::vector<Control>(horizon));
  std::vector<double> costs(static_cast<std::size_t>(parameters_.batch_size), 0.0);
  std::vector<State> best_trajectory;
  double best_cost = std::numeric_limits<double>::infinity();

  for (int sample = 0; sample < parameters_.batch_size; ++sample) {
    State rollout_state = state;
    Control previous = current_velocity;
    std::size_t nearest_index = 0;
    std::vector<State> trajectory;
    trajectory.reserve(horizon);
    double cost = 0.0;

    for (std::size_t t = 0; t < horizon; ++t) {
      Control noise{vx_noise(generator_), wz_noise(generator_)};
      noises[static_cast<std::size_t>(sample)][t] = noise;

      Control control{
        clamp(nominal_controls_[t].vx + noise.vx, parameters_.vx_min, parameters_.vx_max),
        clamp(nominal_controls_[t].wz + noise.wz, -parameters_.wz_max, parameters_.wz_max)};

      rollout_state = integrate(rollout_state, control);
      trajectory.push_back(rollout_state);

      cost += scoreState(rollout_state, path, nearest_index, cost_function);
      cost += scoreControl(control, previous);
      cost += parameters_.gamma *
        ((nominal_controls_[t].vx * noise.vx) / std::max(
          1e-6, parameters_.vx_std * parameters_.vx_std) +
        (nominal_controls_[t].wz * noise.wz) / std::max(
          1e-6, parameters_.wz_std * parameters_.wz_std));
      previous = control;
    }

    const auto & goal = path.back();
    const double dx = rollout_state.x - goal.x;
    const double dy = rollout_state.y - goal.y;
    cost += parameters_.goal_weight * std::hypot(dx, dy);
    cost += parameters_.heading_weight * std::abs(normalizeAngle(rollout_state.theta - goal.theta));

    costs[static_cast<std::size_t>(sample)] = cost;
    if (cost < best_cost) {
      best_cost = cost;
      best_trajectory = trajectory;
    }
  }

  const double min_cost = *std::min_element(costs.begin(), costs.end());
  std::vector<double> weights(costs.size(), 0.0);
  for (std::size_t i = 0; i < costs.size(); ++i) {
    weights[i] = std::exp(-(costs[i] - min_cost) / std::max(1e-6, parameters_.temperature));
  }
  const double weight_sum = std::accumulate(weights.begin(), weights.end(), 0.0);

  if (weight_sum > 1e-12) {
    for (std::size_t t = 0; t < horizon; ++t) {
      double vx_update = 0.0;
      double wz_update = 0.0;
      for (std::size_t sample = 0; sample < weights.size(); ++sample) {
        vx_update += weights[sample] * noises[sample][t].vx;
        wz_update += weights[sample] * noises[sample][t].wz;
      }
      nominal_controls_[t].vx = clamp(
        nominal_controls_[t].vx + vx_update / weight_sum, parameters_.vx_min, parameters_.vx_max);
      nominal_controls_[t].wz = clamp(
        nominal_controls_[t].wz + wz_update / weight_sum, -parameters_.wz_max, parameters_.wz_max);
    }
  }

  const Control command = nominal_controls_.front();
  for (std::size_t i = 1; i < nominal_controls_.size(); ++i) {
    nominal_controls_[i - 1] = nominal_controls_[i];
  }
  nominal_controls_.back() = nominal_controls_.size() >
    1 ? nominal_controls_[nominal_controls_.size() - 2] : command;

  return {command, best_cost, best_trajectory};
}

State MPPI::integrate(const State & state, const Control & control) const
{
  State next = state;
  next.x += control.vx * std::cos(state.theta) * parameters_.model_dt;
  next.y += control.vx * std::sin(state.theta) * parameters_.model_dt;
  next.theta = normalizeAngle(state.theta + control.wz * parameters_.model_dt);
  return next;
}

double MPPI::scoreState(
  const State & state,
  const std::vector<PathPoint> & path,
  std::size_t & nearest_index,
  const CostFunction & cost_function) const
{
  double nearest_distance = std::numeric_limits<double>::infinity();
  std::size_t best_index = nearest_index;
  for (std::size_t i = nearest_index; i < path.size(); ++i) {
    const double distance = std::hypot(state.x - path[i].x, state.y - path[i].y);
    if (distance < nearest_distance) {
      nearest_distance = distance;
      best_index = i;
    }
  }
  nearest_index = best_index;

  const double heading_error = std::abs(normalizeAngle(state.theta - path[best_index].theta));
  const double obstacle_cost = cost_function ? cost_function(state.x, state.y) : 0.0;
  return parameters_.path_weight * nearest_distance +
         parameters_.heading_weight * heading_error +
         parameters_.obstacle_weight * obstacle_cost;
}

double MPPI::scoreControl(const Control & control, const Control & previous) const
{
  const double effort = control.vx * control.vx + control.wz * control.wz;
  const double dvx = control.vx - previous.vx;
  const double dwz = control.wz - previous.wz;
  return parameters_.control_weight * effort + parameters_.smooth_weight * (dvx * dvx + dwz * dwz);
}

double MPPI::normalizeAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

double MPPI::clamp(double value, double min_value, double max_value)
{
  return std::min(std::max(value, min_value), max_value);
}

}  // namespace mppi_controller
