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

#ifndef MPPI_CONTROLLER__MPPI_HPP_
#define MPPI_CONTROLLER__MPPI_HPP_

#include <cstddef>
#include <functional>
#include <random>
#include <vector>

namespace mppi_controller
{

struct State
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct Control
{
  double vx{0.0};
  double wz{0.0};
};

struct PathPoint
{
  double x{0.0};
  double y{0.0};
  double theta{0.0};
};

struct MPPIParameters
{
  int batch_size{800};
  int time_steps{40};
  double model_dt{0.05};
  double temperature{0.3};
  double gamma{0.015};
  double vx_std{0.25};
  double wz_std{0.45};
  double vx_max{0.6};
  double vx_min{-0.2};
  double wz_max{1.4};
  double path_weight{6.0};
  double goal_weight{10.0};
  double heading_weight{1.5};
  double obstacle_weight{20.0};
  double control_weight{0.1};
  double smooth_weight{0.15};
  double prune_distance{1.5};
  double goal_tolerance{0.15};
  double max_costmap_cost{252.0};
};

struct RolloutResult
{
  Control command;
  double best_cost{0.0};
  std::vector<State> best_trajectory;
};

class MPPI
{
public:
  using CostFunction = std::function<double(double, double)>;

  explicit MPPI(const MPPIParameters & parameters = MPPIParameters());

  void setParameters(const MPPIParameters & parameters);
  const MPPIParameters & parameters() const;

  void reset();
  RolloutResult computeCommand(
    const State & state,
    const Control & current_velocity,
    const std::vector<PathPoint> & path,
    const CostFunction & cost_function);

private:
  State integrate(const State & state, const Control & control) const;
  double scoreState(
    const State & state,
    const std::vector<PathPoint> & path,
    std::size_t & nearest_index,
    const CostFunction & cost_function) const;
  double scoreControl(const Control & control, const Control & previous) const;
  static double normalizeAngle(double angle);
  static double clamp(double value, double min_value, double max_value);

  MPPIParameters parameters_;
  std::vector<Control> nominal_controls_;
  std::mt19937 generator_;
};

}  // namespace mppi_controller

#endif  // MPPI_CONTROLLER__MPPI_HPP_
